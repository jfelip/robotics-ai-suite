# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ROS 2 TaskRunner node bridging TaskInterface plugins with physics_sim."""

import json
import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from geometry_msgs.msg import WrenchStamped
from physics_sim.srv import AttachBody, DetachBody, SetBodyJoints, SetBodyPose
from physics_sim_interfaces.msg import SimulationState
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64, String
from std_srvs.srv import Empty, Trigger

from .task_interface import (
    AttachBodyAction,
    DetachBodyAction,
    load_task_plugin,
    ResetWorldAction,
    SetBodyJointsAction,
    SetBodyPoseAction,
    TaskAction,
    TaskInterface,
)

DEFAULT_EVAL_RATE_HZ = 10.0
SERVICE_WAIT_TIMEOUT_S = 2.0
SERVICE_CALL_TIMEOUT_S = 5.0


def _contact_normal_force(contact: Any) -> float:
    """Derive scalar normal force [N] from ContactInfo wrench and normal fields."""
    force = contact.wrench.force
    normal = contact.normal
    normal_norm = math.sqrt(
        normal.x * normal.x + normal.y * normal.y + normal.z * normal.z
    )
    if normal_norm > 0.0:
        dot = force.x * normal.x + force.y * normal.y + force.z * normal.z
        return abs(dot / normal_norm)
    return math.sqrt(force.x * force.x + force.y * force.y + force.z * force.z)


def _sim_state_to_dict(msg: SimulationState) -> Tuple[Dict[str, Any], Dict[str, int]]:
    """Convert a SimulationState ROS message into a plain dict and name->body_id map."""
    bodies: Dict[str, Dict[str, Any]] = {}
    body_ids: Dict[str, int] = {}
    for obj in msg.objects:
        links: Dict[str, Dict[str, Any]] = {}
        for link in obj.links:
            pose = link.pose
            links[link.name] = {
                'pos': [pose.position.x, pose.position.y, pose.position.z],
                'rot': [
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                ],
            }
        bodies[obj.name] = {'links': links}
        body_ids[obj.name] = int(obj.body_id)

    contacts: List[Dict[str, Any]] = []
    for contact in msg.contacts:
        contacts.append({
            'body_a': contact.body_a,
            'link_a': contact.link_a,
            'body_b': contact.body_b,
            'link_b': contact.link_b,
            'normal_force': _contact_normal_force(contact),
        })
    return {'bodies': bodies, 'contacts': contacts}, body_ids


class TaskRunnerNode(Node):
    """Host a TaskInterface plugin and expose standard /task/* ROS interfaces."""

    def __init__(self) -> None:
        super().__init__('rpp_task_runner')
        self.declare_parameter('task_plugin', '')
        self.declare_parameter('task_params_json', '{}')
        self.declare_parameter('sim_prefix', 'physics_sim')
        self.declare_parameter('robot_name', '')
        self.declare_parameter('wrench_topic', '')
        self.declare_parameter('eval_rate_hz', DEFAULT_EVAL_RATE_HZ)

        plugin_spec = self.get_parameter('task_plugin').get_parameter_value().string_value
        params_json = self.get_parameter('task_params_json').get_parameter_value().string_value
        self._sim_prefix = (
            self.get_parameter('sim_prefix').get_parameter_value().string_value.strip('/')
        )
        self._robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        wrench_topic = self.get_parameter('wrench_topic').get_parameter_value().string_value
        eval_rate = float(self.get_parameter('eval_rate_hz').value)

        task_params = json.loads(params_json) if params_json else {}
        self._task: TaskInterface = load_task_plugin(plugin_spec, params=task_params)
        self._latest_state: Optional[Dict[str, Any]] = None
        self._body_ids: Dict[str, int] = {}
        self._wrenches: Dict[str, Dict[str, Any]] = {}
        self._terminal_eval: Optional[Any] = None
        self._trial_start_monotonic = time.monotonic()
        self._resetting = False
        self._state_lock = threading.Lock()

        self._client_group = ReentrantCallbackGroup()
        self._service_group = MutuallyExclusiveCallbackGroup()

        prefix = f'/{self._sim_prefix}' if self._sim_prefix else ''
        self._state_sub = self.create_subscription(
            SimulationState,
            f'{prefix}/simulation_state',
            self._on_sim_state,
            10,
            callback_group=self._client_group,
        )
        if wrench_topic:
            self._wrench_sub = self.create_subscription(
                WrenchStamped,
                wrench_topic,
                lambda msg: self._on_wrench(wrench_topic, msg),
                20,
                callback_group=self._client_group,
            )

        self._reset_sim_cli = self.create_client(
            Empty, f'{prefix}/reset', callback_group=self._client_group
        )
        self._set_pose_cli = self.create_client(
            SetBodyPose, f'{prefix}/set_body_pose', callback_group=self._client_group
        )
        self._set_joints_cli = self.create_client(
            SetBodyJoints, f'{prefix}/set_body_joints', callback_group=self._client_group
        )
        self._attach_cli = self.create_client(
            AttachBody, f'{prefix}/attach_body', callback_group=self._client_group
        )
        self._detach_cli = self.create_client(
            DetachBody, f'{prefix}/detach_body', callback_group=self._client_group
        )

        self._status_pub = self.create_publisher(String, '/task/status', 10)
        self._score_pub = self.create_publisher(Float64, '/task/score', 10)
        self._reset_srv = self.create_service(
            Trigger, '/task/reset', self._on_reset, callback_group=self._service_group
        )
        self._eval_timer = self.create_timer(
            1.0 / max(eval_rate, 0.5),
            self._on_eval_timer,
            callback_group=self._service_group,
        )
        self.get_logger().info(
            f"TaskRunner ready with plugin '{plugin_spec}' (robot='{self._robot_name}')"
        )

    def _on_sim_state(self, msg: SimulationState) -> None:
        with self._state_lock:
            if self._resetting:
                return
            state_dict, body_ids = _sim_state_to_dict(msg)
            self._latest_state = state_dict
            self._body_ids = body_ids

    def _on_wrench(self, topic: str, msg: WrenchStamped) -> None:
        with self._state_lock:
            if self._resetting:
                return
            self._wrenches[topic] = {
                'force': [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z],
                'torque': [msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z],
            }

    def _call_service_sync(self, client: Any, request: Any, label: str) -> Any:
        """Wait for a simulator service, invoke it, and return the response or raise."""
        if not client.wait_for_service(timeout_sec=SERVICE_WAIT_TIMEOUT_S):
            raise RuntimeError(f"Simulator service '{label}' is unavailable")
        done_event = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _fut: done_event.set())
        if not done_event.wait(timeout=SERVICE_CALL_TIMEOUT_S):
            raise RuntimeError(f"Timed out waiting for simulator service '{label}'")
        exc = future.exception()
        if exc is not None:
            raise RuntimeError(f"Simulator service '{label}' raised: {exc}") from exc
        result = future.result()
        if hasattr(result, 'success') and not result.success:
            detail = getattr(result, 'response_string', '') or 'unknown failure'
            raise RuntimeError(f"Simulator service '{label}' failed: {detail}")
        return result

    def _resolve_body_id(self, action: SetBodyJointsAction) -> int:
        """Resolve a SetBodyJointsAction target to its numeric simulator body_id."""
        if action.body_id is not None:
            return int(action.body_id)
        with self._state_lock:
            body_id = self._body_ids.get(action.body_name)
        if body_id is None:
            raise RuntimeError(
                f"Cannot resolve body_id for '{action.body_name}' from SimulationState"
            )
        return body_id

    def _execute_action(self, action: TaskAction) -> None:
        if isinstance(action, ResetWorldAction):
            self._call_service_sync(self._reset_sim_cli, Empty.Request(), 'reset')
        elif isinstance(action, SetBodyPoseAction):
            req = SetBodyPose.Request()
            req.body_name = action.body_name
            req.position = [float(v) for v in action.pos]
            req.orientation = [float(v) for v in action.rot]
            self._call_service_sync(self._set_pose_cli, req, 'set_body_pose')
        elif isinstance(action, SetBodyJointsAction):
            req = SetBodyJoints.Request()
            req.body_id = self._resolve_body_id(action)
            values = [float(v) for v in action.joint_values]
            req.joint_values = values
            if action.joint_indices is not None:
                req.joint_indices = [int(i) for i in action.joint_indices]
            else:
                req.joint_indices = list(range(len(values)))
            self._call_service_sync(self._set_joints_cli, req, 'set_body_joints')
        elif isinstance(action, AttachBodyAction):
            req = AttachBody.Request()
            req.parent_body_name = action.parent_body
            req.parent_link_name = action.parent_link
            req.child_body_name = action.child_body
            req.child_link_name = action.child_link
            req.disable_collisions = bool(action.disable_collisions)
            req.max_force = float(action.max_force)
            self._call_service_sync(self._attach_cli, req, 'attach_body')
        elif isinstance(action, DetachBodyAction):
            req = DetachBody.Request()
            req.child_body_name = action.child_body
            self._call_service_sync(self._detach_cli, req, 'detach_body')
        else:
            raise TypeError(f'Unsupported TaskAction type: {type(action).__name__}')

    def _on_reset(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        with self._state_lock:
            self._resetting = True
        try:
            actions = self._task.reset(robot_name=self._robot_name)
            for action in actions:
                self._execute_action(action)
            with self._state_lock:
                self._latest_state = None
                self._wrenches.clear()
                self._terminal_eval = None
                self._trial_start_monotonic = time.monotonic()
            response.success = True
            response.message = f'Executed {len(actions)} reset actions'
        except Exception as exc:
            self.get_logger().error(f'Task reset failed: {exc}')
            response.success = False
            response.message = str(exc)
        finally:
            with self._state_lock:
                self._resetting = False
        return response

    def _on_eval_timer(self) -> None:
        with self._state_lock:
            if self._resetting:
                return
            state = self._latest_state
            wrenches = dict(self._wrenches)
            terminal_eval = self._terminal_eval
        if terminal_eval is not None:
            evaluation = terminal_eval
        else:
            if state is None:
                return
            elapsed = time.monotonic() - self._trial_start_monotonic
            evaluation = self._task.evaluate(state, wrenches, elapsed)
            if evaluation.done:
                with self._state_lock:
                    self._terminal_eval = evaluation
        if self._status_pub.get_subscription_count() > 0:
            status_msg = String()
            status_msg.data = json.dumps(evaluation.to_dict())
            self._status_pub.publish(status_msg)
        if self._score_pub.get_subscription_count() > 0:
            score_msg = Float64()
            score_msg.data = float(evaluation.score)
            self._score_pub.publish(score_msg)


def main(args: Optional[List[str]] = None) -> None:
    """Entry point for the rpp_task_runner node."""
    rclpy.init(args=args)
    node = TaskRunnerNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
