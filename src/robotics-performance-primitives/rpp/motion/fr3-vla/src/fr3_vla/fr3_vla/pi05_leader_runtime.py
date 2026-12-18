# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Pi0.5 inference as the GELLO leader of the FR3, with an operator console.

A Pi0.5 policy replaces the human GELLO leader of the joint impedance stack used for
data collection. The policy predicts joint velocities; the runtime integrates them into
a leader joint-position target and publishes it on the leader topic, so the 1 kHz
``franka_fr3_arm_controllers/JointImpedanceController`` drives the FR3 exactly as it
followed the human. Gripper targets go directly to the position and effort interfaces
of the continuous gripper node. Homing runs on the velocity controller, and an optional
PEG filter routes the policy joint velocity through the IK.

The runtime starts disarmed. The operator console engages and starts inference with
``r``, stops with ``e``, homes with ``h``, and shows live inference latency, rate and
step counts. Headless (``--no-tui`` or ``headless: true`` in the deployment file) it
only serves the mode services ``/fr3_vla_pi05_leader/{start_inference,stop_inference,
get_status}``. ``--dry-run`` runs the policy without commanding the robot.

Run with ROS 2 sourced and physicalai importable, e.g.::

    ros2 run fr3_vla pi05_leader_runtime --deployment-config /path/to/deployment.yaml

The components live in :mod:`fr3_vla.pi05`; this module is the process entry point.
"""

from __future__ import annotations

import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.utilities import remove_ros_args

from fr3_vla.pi05.inference import InferenceController
from fr3_vla.pi05.node import Pi05LeaderRuntime
from fr3_vla.pi05.operator_control import Operator
from fr3_vla.pi05.run_state import RunState
from fr3_vla.pi05.tui import OperatorConsole, RawTerminal
from fr3_vla.pi05_configuration import load_runtime_config, parse_runtime_args

__all__ = ["InferenceController", "Operator", "Pi05LeaderRuntime", "RunState", "main"]

# Runtime settings that the legacy command line can override.
_CLI_OVERRIDES = ("request_threshold", "speed_scale", "action_mode", "position_encoding")


def _run_headless(node, controller, args, _cfg: dict | None = None) -> int:
    """Serve the mode services until shutdown; inference only starts on request.

    ``_cfg`` is ignored; it keeps the historical ``(node, controller, args, cfg)`` call.
    """
    operator = Operator(node, controller, args)
    deadline = time.monotonic() + args.ready_timeout
    node.get_logger().info("Headless service started disarmed; waiting for explicit start request")
    try:
        while rclpy.ok() and not operator.quit_requested:
            if controller.model_load_error:
                return 1
            if controller.model is None and time.monotonic() > deadline:
                node.get_logger().error("Model loading exceeded ready_timeout; exiting disarmed")
                return 1
            operator.poll_finished()
            time.sleep(0.05)
    except KeyboardInterrupt:
        return 0
    finally:
        operator.quit()
    return 0


def _run_tui(node, controller, args) -> int:
    """Run the interactive operator console until the operator quits."""
    terminal = RawTerminal()
    if not terminal.enable():
        sys.stderr.write("Interactive terminal required; use --no-tui for headless.\n")
        return 1

    # Open the panel immediately; camera/arm readiness shows live and start() gates on it.
    operator = Operator(node, controller, args)
    if args.home_on_start and not args.dry_run:
        operator.home()
    try:
        OperatorConsole(operator).run(terminal)
    finally:
        terminal.restore()
        operator.quit()
    return 0


def _shutdown(node, controller, executor, spin_thread: threading.Thread) -> None:
    """Stop inference, release the gripper and the leader path, then tear down ROS."""
    try:
        controller.stop(join=True)
    except Exception as error:
        node.get_logger().error(f"Runtime shutdown failed: {error}")
    if rclpy.ok():
        node.stop_gripper()
        node.set_publishing(False)
    else:
        node.get_logger().warning(
            "ROS context closed; stop acknowledgement unavailable, hardware watchdog applies"
        )
    executor.shutdown(timeout_sec=5.0)
    spin_thread.join(timeout=2.0)
    node.destroy_node()
    rclpy.try_shutdown()


def main(argv: list[str] | None = None) -> int:
    raw_argv = sys.argv if argv is None else argv
    args = parse_runtime_args(remove_ros_args(raw_argv)[1:])
    cfg = load_runtime_config(args.config)
    for key in _CLI_OVERRIDES:
        if getattr(args, key) is not None:
            cfg[key] = getattr(args, key)

    rclpy.init(args=raw_argv)
    node = Pi05LeaderRuntime(cfg, task=args.task, dry_run=args.dry_run)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    def spin() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            return

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    controller = InferenceController(node, args, cfg)
    try:
        if args.no_tui:
            return _run_headless(node, controller, args)
        return _run_tui(node, controller, args)
    finally:
        _shutdown(node, controller, executor, spin_thread)


if __name__ == "__main__":
    sys.exit(main())
