# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ROS 2 node for time-aligned action-chunk execution and visualization."""

from __future__ import annotations

import contextlib
import copy
import threading
import time
from typing import Iterator, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, Float64MultiArray
from std_srvs.srv import Trigger

from .action_executor import ActionExecutor, CompiledTrajectory, ExecutorCommand
from .controller_switcher import ControllerSwitchCoordinator
from .parameters import ExecutorParameters
from .visualization import TrajectoryVisualizer

NODE_NAME = "action_chunk_executor"


def _latest_only_qos(
    reliability: ReliabilityPolicy, durability: DurabilityPolicy
) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=reliability,
        durability=durability,
    )


class ActionChunkExecutorNode(Node):
    """Execute timestamped ACT chunks while isolating the 250 Hz command path."""

    CONTROL_RATE_HZ = 250.0

    def __init__(self) -> None:
        """Create independent reception, control, service, and visualization paths."""
        super().__init__(NODE_NAME)
        params = ExecutorParameters.declare(self)

        self._action_mode = params.action_mode
        self._base_frame = params.base_frame
        self._debug = params.debug
        self._zero_hold_s = params.zero_hold_time_s
        self._input_timeout_s = params.input_timeout_s
        self._publish_zero_on_completion = params.publish_zero_on_completion
        self._release_controllers_on_completion = params.release_controllers_on_completion
        self._publish_gripper_commands = params.publish_gripper_commands
        self._gripper_command_message_type = params.gripper_command_message_type
        self._gripper_command_mode = params.gripper_command_mode
        self._gripper_closed_position = params.gripper_closed_position
        self._gripper_open_position = params.gripper_open_position
        self._gripper_effort_n = params.gripper_effort_n
        self._gripper_quantization_m = params.gripper_quantization_m

        self._trajectory_group = MutuallyExclusiveCallbackGroup()
        self._control_group = MutuallyExclusiveCallbackGroup()
        self._visualization_group = MutuallyExclusiveCallbackGroup()
        self._services_group = MutuallyExclusiveCallbackGroup()

        self._visualizer = TrajectoryVisualizer(
            self,
            marker_topic=params.marker_topic,
            base_frame=params.base_frame,
            end_effector_frame=params.end_effector_frame,
            joint_state_topic=params.joint_state_topic,
            action_mode=params.action_mode,
            action_dt=1.0 / params.trajectory_rate_hz,
            robot_urdf=params.robot_urdf,
            robot_model_ee_frame=params.robot_model_ee_frame,
        )
        self._create_command_publishers(params)
        self._create_policy_interfaces(params)
        self._action_executor = self._create_action_executor(params)
        self._controller_switcher = self._create_controller_switcher(params)

        # Lock order is command -> state. Never publish with state held:
        # completion helpers acquire it again, and it is not reentrant.
        self._command_lock = threading.RLock()
        self._state_lock = threading.Lock()
        self._command_epoch = 0
        self._motion_requested = False
        self._activation_suppressed = False
        self._stopping_generation: Optional[int] = None
        self._zero_until_monotonic = 0.0
        self._last_chunk_received_monotonic = 0.0
        self._last_debug_generation: Optional[int] = None
        self._last_debug_action_index: Optional[int] = None
        self._last_exhaustion_warning_generation: Optional[int] = None
        self._last_activation_warning = 0.0

        self._control_timer = self.create_timer(
            1.0 / self.CONTROL_RATE_HZ,
            self._control_callback,
            callback_group=self._control_group,
        )
        self._controller_timer = self.create_timer(
            0.1,
            self._controller_poll_callback,
            callback_group=self._services_group,
        )
        self._publish_ready(False)
        self._visualization_timer = (
            self.create_timer(
                1.0 / params.visualization_rate_hz,
                self._visualization_callback,
                callback_group=self._visualization_group,
            )
            if params.visualization_rate_hz > 0.0
            else None
        )

        self.get_logger().info(
            "Action chunk executor ready: mode=%s dimension=%d input=%s, twist=%s, manager=%s, "
            "%.0f Hz control"
            % (
                self._action_mode,
                self._action_executor.action_dimension,
                params.action_topic,
                params.twist_topic,
                self._controller_switcher.manager_name,
                self.CONTROL_RATE_HZ,
            )
        )
        self._controller_switcher.startup_probe(prepare=params.prepare_on_start)

    def _create_command_publishers(self, params: ExecutorParameters) -> None:
        """Create the arm (Twist or joint velocity) and gripper command outputs."""
        self._twist_pub = self.create_publisher(
            TwistStamped,
            params.twist_topic,
            _latest_only_qos(ReliabilityPolicy.RELIABLE, DurabilityPolicy.VOLATILE),
        )
        self._joint_velocity_pub = self.create_publisher(
            Float64MultiArray, params.joint_velocity_input_topic, 1
        )
        self._gripper_pub = self.create_publisher(
            Float64MultiArray
            if self._gripper_command_message_type == "float64_multi_array"
            else Float64,
            params.gripper_command_topic,
            1,
        )

    def _create_policy_interfaces(self, params: ExecutorParameters) -> None:
        """Create the chunk input, readiness output, provider feedback and services."""
        action_reliability = (
            ReliabilityPolicy.RELIABLE
            if params.action_qos_reliability.lower() == "reliable"
            else ReliabilityPolicy.BEST_EFFORT
        )
        self._trajectory_sub = self.create_subscription(
            Float64MultiArray,
            params.action_topic,
            self._trajectory_callback,
            _latest_only_qos(action_reliability, DurabilityPolicy.VOLATILE),
            callback_group=self._trajectory_group,
        )
        ready_qos = _latest_only_qos(ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL)
        self._ready_pub = self.create_publisher(Bool, params.ready_topic, ready_qos)
        self._diff_ik_feedback_sub = (
            self.create_subscription(
                Bool, params.diff_ik_feedback_topic, self._diff_ik_feedback_callback, ready_qos
            )
            if params.diff_ik_feedback_topic
            else None
        )
        self._velocity_shaping_feedback_sub = (
            self.create_subscription(
                Bool,
                params.velocity_shaping_feedback_topic,
                self._velocity_shaping_feedback_callback,
                ready_qos,
            )
            if params.velocity_shaping_feedback_topic
            else None
        )
        self._prepare_service = self.create_service(
            Trigger,
            params.prepare_service,
            self._prepare_callback,
            callback_group=self._services_group,
        )
        self._stop_service = self.create_service(
            Trigger,
            params.stop_service,
            self._stop_callback,
            callback_group=self._services_group,
        )

    def _create_action_executor(self, params: ExecutorParameters) -> ActionExecutor:
        """Create the execution core on this node's ROS clock."""
        executor = ActionExecutor(
            trajectory_rate_hz=params.trajectory_rate_hz,
            clock=self._now,
            blend_time_s=params.blend_time_s,
            max_future_timestamp_s=params.max_future_timestamp_s,
            max_linear_speed_mps=params.max_linear_speed_mps,
            max_angular_speed_rad_s=params.max_angular_speed_rad_s,
            action_mode=params.action_mode,
            execution_timestamp_mode=params.execution_timestamp_mode,
        )
        if params.action_dimension not in (0, executor.action_dimension):
            raise ValueError(
                f"action_dimension {params.action_dimension} does not match "
                f"{params.action_mode} ({executor.action_dimension})"
            )
        return executor

    def _create_controller_switcher(
        self, params: ExecutorParameters
    ) -> ControllerSwitchCoordinator:
        """Create the ros2_control and motion-provider lifecycle coordinator."""
        return ControllerSwitchCoordinator(
            node=self,
            controller_manager_name=params.controller_manager_name,
            motion_controllers=(
                list(params.motion_controllers) if params.manage_controllers else []
            ),
            conflicting_controllers=[name for name in params.conflicting_controllers if name],
            diff_ik_enable_service=params.diff_ik_enable_service,
            velocity_shaping_enable_service=params.velocity_shaping_enable_service,
            recovery_service=params.recovery_service,
            recovery_settle_s=params.recovery_settle_s,
            recovery_timeout_s=params.recovery_timeout_s,
            callback_group=self._services_group,
            diff_ik_feedback_required=bool(params.diff_ik_feedback_topic),
            velocity_shaping_feedback_required=bool(params.velocity_shaping_feedback_topic),
            switch_timeout_s=params.controller_switch_timeout_s,
            state_refresh_s=params.controller_state_refresh_s,
        )

    def _now(self) -> float:
        """Return this node's ROS clock as floating-point seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    # Services, readiness and provider feedback.

    def _prepare_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        with self._command_lock:
            self._publish_ready(False)
            with self._state_lock:
                # Preparation owns controller readiness, not the command
                # stream. Only an accepted trajectory starts publication.
                # Preserve any in-flight trajectory/completion hold.
                self._activation_suppressed = False
            self._controller_switcher.prepare()
            response.success = True
            response.message = "Controller preparation requested"
        return response

    def _stop_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        del request
        # Wait for all in-flight arm/twist AND gripper writes before replying.
        with self._command_lock:
            self._publish_ready(False)
            self._suppress_commands()
            self._controller_switcher.request_active(False, release_controllers=False)
            response.success = True
            response.message = "Action-chunk executor stopped"
        # Marker cleanup cannot emit motion commands; keep it off dispatch.
        self._clear_markers()
        return response

    def _suppress_commands(self) -> None:
        """Latch silence and clear execution while the command lock is held."""
        with self._state_lock:
            publish_terminal_zero = not self._activation_suppressed
            self._motion_requested = False
            self._activation_suppressed = True
            self._command_epoch += 1
            self._stopping_generation = None
            self._zero_until_monotonic = 0.0
        if publish_terminal_zero:
            self._publish_zero_command()
        self._action_executor.clear()

    def _controller_poll_callback(self) -> None:
        self._controller_switcher.poll()
        self._publish_ready(self._controller_switcher.is_active())

    def _publish_ready(self, ready: bool) -> None:
        self._ready_pub.publish(Bool(data=bool(ready)))

    def _diff_ik_feedback_callback(self, message: Bool) -> None:
        """Update Diff-IK state from its authoritative downstream provider."""
        self._controller_switcher.update_diff_ik_state(message.data)

    def _velocity_shaping_feedback_callback(self, message: Bool) -> None:
        """Update velocity-shaping state from its authoritative provider."""
        self._controller_switcher.update_velocity_shaping_state(message.data)

    # Chunk reception.

    def _trajectory_callback(self, msg: Float64MultiArray) -> None:
        """Validate and install a timestamped action chunk immediately.

        Wire format::

            data[0]  = observation timestamp in ROS-clock seconds
            data[1:] = flattened actions

        Each action is ``[dx, dy, dz, rot6d(6), gripper]``.
        """
        data = np.asarray(msg.data, dtype=np.float64)
        actions = self._chunk_actions(data)
        if actions is None:
            return
        staged = self._stage_executor()
        if staged is None:
            return
        staged_executor, command_epoch = staged

        received_at = self._now()
        marker_linear_deltas = self._marker_deltas_for_actions(actions)
        previous_generation = staged_executor.current_generation()
        try:
            accepted = staged_executor.new_trajectory(
                actions=actions,
                observation_timestamp=float(data[0]),
                received_timestamp=received_at,
                marker_linear_deltas=marker_linear_deltas,
            )
        except ValueError as exc:
            self.get_logger().error(f"Rejected action chunk: {exc}")
            return

        if not accepted:
            if self._debug:
                self.get_logger().info("Ignored stale or out-of-order action chunk")
            return
        if self._install_executor(staged_executor, command_epoch) and self._debug:
            self._log_received_chunk(staged_executor, received_at, previous_generation)

    def _chunk_actions(self, data: np.ndarray) -> Optional[np.ndarray]:
        """Return the chunk's actions as rows, or ``None`` for a malformed message."""
        action_dimension = self._action_executor.action_dimension
        if data.size < 1 + action_dimension:
            self.get_logger().error(f"Invalid action chunk: received {data.size} values")
            return None
        action_data = data[1:]
        if action_data.size % action_dimension != 0:
            self.get_logger().error(
                f"Invalid action payload: {action_data.size} values is not divisible "
                f"by action dimension {action_dimension} ({self._action_mode})"
            )
            return None
        return action_data.reshape(-1, action_dimension)

    def _stage_executor(self) -> Optional[tuple[ActionExecutor, int]]:
        """Copy the live executor for off-lock compilation, unless stopped."""
        with self._command_lock:
            with self._state_lock:
                if self._activation_suppressed:
                    return None
                command_epoch = self._command_epoch
            # The core combines compilation and installation. Stage on a
            # shallow copy so its immutable trajectory arrays can be shared,
            # but a late compile cannot mutate the live executor after stop.
            staged_executor = copy.copy(self._action_executor)
            staged_executor._lock = threading.Lock()
        return staged_executor, command_epoch

    def _install_executor(self, staged_executor: ActionExecutor, command_epoch: int) -> bool:
        """Atomically replace the live executor unless a stop intervened."""
        with self._command_lock:
            with self._state_lock:
                if self._activation_suppressed or command_epoch != self._command_epoch:
                    return False
                # Reception callbacks are mutually exclusive. Only control
                # may have advanced while compiling; retain its latest blend
                # source (or None if completion cleared the previous chunk).
                staged_executor._pre_switch_command = self._action_executor._last_command
                staged_executor._last_command = self._action_executor._last_command
                self._action_executor = staged_executor
                was_motion_requested = self._motion_requested
                self._last_chunk_received_monotonic = time.monotonic()
                self._motion_requested = True
                self._stopping_generation = None
                self._zero_until_monotonic = 0.0

            # Installation and activation are atomic with stop and dispatch.
            # Replacement chunks must not insert a zero-command stutter.
            if not was_motion_requested:
                self._publish_zero_command()
            self._controller_switcher.request_active(True)
        return True

    def _log_received_chunk(
        self,
        staged_executor: ActionExecutor,
        received_at: float,
        previous_generation: int,
    ) -> None:
        snapshot = staged_executor.snapshot(received_at)
        trajectory = snapshot.trajectory
        if trajectory is None:
            return
        self.get_logger().info(
            "Received chunk generation=%d actions=%d observation_age=%.3fs "
            "active_action=%d/%d phase=%.3f%s"
            % (
                trajectory.generation,
                trajectory.length,
                received_at - trajectory.observation_timestamp,
                snapshot.action_index,
                trajectory.length,
                snapshot.action_phase,
                (
                    f" replaced_generation={previous_generation}"
                    if previous_generation > 0
                    else ""
                ),
            )
        )

    # 250 Hz command dispatch.

    def _control_callback(self) -> None:
        """Publish only the time-aligned command from the independent 250 Hz timer."""
        with self._command_lock:
            self._dispatch_control()

    def _dispatch_control(self) -> None:
        """Sample state and publish one tick while the command lock is held."""
        now = self._now()
        monotonic_now = time.monotonic()

        with self._state_lock:
            motion_requested = self._motion_requested
            stopping_generation = self._stopping_generation
            last_chunk_received = self._last_chunk_received_monotonic

        if not motion_requested:
            return
        if self._input_timed_out(last_chunk_received, monotonic_now):
            self._begin_stop(self._action_executor.current_generation(), monotonic_now)
            return
        if stopping_generation is not None:
            self._continue_stop(stopping_generation, monotonic_now)
            return

        trajectory = self._action_executor.snapshot(now).trajectory
        if trajectory is None:
            # An idle prepared executor must not overwrite teleop's Twist
            # input (or compete with another joint-velocity producer).
            return

        generation = self._action_executor.current_generation()
        if self._action_executor.is_finished(now):
            self._finish_trajectory(generation, trajectory, now, monotonic_now)
            return
        if self._hold_until_controllers_active(monotonic_now):
            return
        self._publish_sample(generation, now)

    def _input_timed_out(self, last_chunk_received: float, monotonic_now: float) -> bool:
        """Return whether the optional policy-input watchdog has expired."""
        return (
            self._input_timeout_s > 0.0
            and last_chunk_received > 0.0
            and monotonic_now - last_chunk_received >= self._input_timeout_s
        )

    def _finish_trajectory(
        self,
        generation: int,
        trajectory: CompiledTrajectory,
        now: float,
        monotonic_now: float,
    ) -> None:
        """Report an exhausted chunk once and start its completion hold."""
        if generation != self._last_exhaustion_warning_generation:
            self._last_exhaustion_warning_generation = generation
            self.get_logger().warning(
                "\033[1;33mVLA ACTION CHUNKS EXHAUSTED: "
                f"generation={generation} horizon={trajectory.length} "
                f"age={now - trajectory.observation_timestamp:.3f}s; "
                "waiting for a replacement chunk\033[0m"
            )
        if self._debug:
            self.get_logger().info(
                f"Finished chunk generation={generation}; beginning zero hold"
            )
        self._begin_stop(generation, monotonic_now)

    def _hold_until_controllers_active(self, monotonic_now: float) -> bool:
        """Publish zero and return ``True`` until the motion path is verified."""
        # Safety-first: non-zero commands are emitted only after ros2_control has
        # confirmed every configured motion controller as active.
        if self._controller_switcher.is_active():
            return False
        self._publish_zero_command()
        if self._debug and monotonic_now - self._last_activation_warning >= 2.0:
            self._last_activation_warning = monotonic_now
            self.get_logger().warning(
                "Waiting for controller activation: " + self._controller_switcher.status()
            )
        return True

    def _publish_sample(self, generation: int, now: float) -> None:
        """Publish the arm and gripper command sampled at ``now``."""
        command = self._action_executor.sample(now)
        if command is None:
            # Handles the small allowed case where an observation timestamp lies
            # slightly in the future.
            self._publish_zero_command()
            return
        if self._debug:
            self._log_execution_progress(generation, command, now)
        self._publish_command(command)
        if self._publish_gripper_commands:
            self._publish_gripper(command.gripper)

    def _log_execution_progress(
        self, generation: int, command: ExecutorCommand, now: float
    ) -> None:
        """Log each newly entered action slot once."""
        if (
            generation == self._last_debug_generation
            and command.action_index == self._last_debug_action_index
        ):
            return
        snapshot = self._action_executor.snapshot(now)
        trajectory = snapshot.trajectory
        if trajectory is not None:
            self.get_logger().info(
                "Executing chunk generation=%d action=%d/%d phase=%.3f "
                "progress=%.1f%% age=%.3fs"
                % (
                    generation,
                    command.action_index + 1,
                    trajectory.length,
                    command.action_phase,
                    100.0 * snapshot.trajectory_position / trajectory.length,
                    now - trajectory.observation_timestamp,
                )
            )
        self._last_debug_generation = generation
        self._last_debug_action_index = command.action_index

    # Completion and zero hold.

    def _begin_stop(self, generation: int, monotonic_now: float) -> None:
        """Start an atomic zero-command hold for one trajectory generation."""
        if generation <= 0:
            return

        with self._state_lock:
            if self._stopping_generation is not None:
                return
            if self._action_executor.current_generation() != generation:
                return
            self._stopping_generation = generation
            self._zero_until_monotonic = monotonic_now + self._zero_hold_s

        if self._publish_zero_on_completion and self._controller_switcher.is_active():
            self._publish_zero_command()

        if not self._publish_zero_on_completion or self._zero_hold_s == 0.0:
            self._continue_stop(generation, monotonic_now)

    def _continue_stop(self, generation: int, monotonic_now: float) -> None:
        """Hold zero, then clear only the generation that initiated the stop."""
        with self._state_lock:
            if self._stopping_generation != generation:
                return
            zero_until = self._zero_until_monotonic

        if self._action_executor.current_generation() != generation:
            # A newer trajectory has already superseded this stop request.
            with self._state_lock:
                if self._stopping_generation == generation:
                    self._stopping_generation = None
            return

        if self._publish_zero_on_completion and self._controller_switcher.is_active():
            self._publish_zero_command()

        if self._publish_zero_on_completion and monotonic_now < zero_until:
            return

        if self._action_executor.clear(expected_generation=generation):
            self._complete_stop(generation)

    def _complete_stop(self, generation: int) -> None:
        """Leave motion after the stopped generation has been cleared."""
        with self._state_lock:
            if self._stopping_generation != generation:
                return
            self._stopping_generation = None
            self._motion_requested = False
            self._zero_until_monotonic = 0.0
            release_controllers = (
                self._release_controllers_on_completion
                and self._action_executor.current_generation() == generation
            )

        # Keep Diff-IK and its CBF filter active across receding-horizon chunk
        # boundaries in joint-velocity mode. Stopping and restarting it for
        # every 15-step chunk causes a visible controller handoff and stutter.
        if self._action_mode != "joint_velocity" or release_controllers:
            self._controller_switcher.request_active(
                False,
                release_controllers=release_controllers,
                release_diff_ik=True,
            )

        if self._debug:
            self.get_logger().info(f"Cleared completed chunk generation={generation}")

        self._clear_markers()

    # Command outputs.

    def _publish_command(self, command: ExecutorCommand) -> None:
        if self._action_mode == "joint_velocity":
            self._joint_velocity_pub.publish(
                Float64MultiArray(
                    data=[float(value) for value in command.joint_velocity]
                )
            )
            return
        self._publish_twist(command)

    def _publish_twist(self, command: ExecutorCommand) -> None:
        """Publish one base-frame Cartesian velocity command."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        msg.twist.linear.x = float(command.linear_velocity[0])
        msg.twist.linear.y = float(command.linear_velocity[1])
        msg.twist.linear.z = float(command.linear_velocity[2])
        msg.twist.angular.x = float(command.angular_velocity[0])
        msg.twist.angular.y = float(command.angular_velocity[1])
        msg.twist.angular.z = float(command.angular_velocity[2])
        self._twist_pub.publish(msg)

    def _publish_zero_command(self) -> None:
        if self._action_mode == "joint_velocity":
            self._joint_velocity_pub.publish(Float64MultiArray(data=[0.0] * 7))
            return
        self._publish_zero_twist()

    def _publish_zero_twist(self) -> None:
        """Publish an explicit zero Cartesian velocity."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        self._twist_pub.publish(msg)

    def _publish_gripper(self, normalized_position: float) -> None:
        """Publish normalized policy gripper output to the selected interface."""
        value = max(0.0, min(1.0, float(normalized_position)))
        if self._gripper_command_mode == "effort":
            effort = -1.1 if value >= 0.999 else self._gripper_effort_n
            self._publish_gripper_value(effort)
            return
        position = self._gripper_closed_position + value * (
            self._gripper_open_position - self._gripper_closed_position
        )
        position = round(position / self._gripper_quantization_m) * (
            self._gripper_quantization_m
        )
        position = max(
            self._gripper_closed_position,
            min(self._gripper_open_position, position),
        )
        self._publish_gripper_value(position)

    def _publish_gripper_value(self, value: float) -> None:
        """Publish the configured real-robot or simulator command type."""
        if self._gripper_command_message_type == "float64_multi_array":
            self._gripper_pub.publish(Float64MultiArray(data=[value]))
        else:
            self._gripper_pub.publish(Float64(data=value))

    # Visualization.

    def _visualization_callback(self) -> None:
        """Publish skipped, executed, current, and future chunk progress in RViz."""
        self._visualizer.publish(self._action_executor.snapshot(self._now()))

    def _marker_deltas_for_actions(self, actions: np.ndarray) -> Optional[np.ndarray]:
        """Predict marker translations for joint-velocity actions, if possible."""
        return self._visualizer.marker_deltas(actions)

    def _clear_markers(self) -> None:
        self._visualizer.clear()

    # Shutdown.

    def prepare_shutdown(self) -> None:
        """Put the command path in a safe state before node destruction."""
        with self._command_lock:
            self._suppress_commands()
            self._controller_switcher.request_active(False)
        self._clear_markers()

    def controllers_stopped(self) -> bool:
        """Return whether managed controllers are verified non-active."""
        return self._controller_switcher.is_inactive()


@contextlib.contextmanager
def _stop_on_shutdown(context: Context) -> Iterator[None]:
    """Treat Ctrl-C and an external shutdown of ``context`` as a normal stop."""
    try:
        yield
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        # rclpy's signal handler shuts the context down from another thread, so
        # the executor may fail to rebuild its wait set: that is a normal stop.
        if context.ok():
            raise


def _release_motion_path(
    node: ActionChunkExecutorNode,
    executor: MultiThreadedExecutor,
    timeout_s: float = 1.0,
) -> None:
    """Silence commands and wait briefly for controller release while ROS is up."""
    if not executor.context.ok():
        return
    node.prepare_shutdown()
    deadline = time.monotonic() + timeout_s
    while (
        executor.context.ok()
        and not node.controllers_stopped()
        and time.monotonic() < deadline
    ):
        executor.spin_once(timeout_sec=0.05)


def main(args=None) -> None:
    """Run with separate worker threads so slow paths cannot serialize control."""
    rclpy.init(args=args)
    try:
        node = ActionChunkExecutorNode()
    except ValueError as error:
        get_logger(NODE_NAME).fatal(f"Invalid configuration: {error}")
        rclpy.try_shutdown()
        raise SystemExit(1) from None
    # Four explicit callback groups plus the TransformListener's default group.
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    try:
        with _stop_on_shutdown(executor.context):
            executor.spin()
    finally:
        with _stop_on_shutdown(executor.context):
            _release_motion_path(node, executor)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
