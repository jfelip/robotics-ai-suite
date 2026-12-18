# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Run state machine of the Pi0.5 runtime and the mode-orchestrator services."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import Trigger

from fr3_vla.pi05.run_state import RunState

START_INFERENCE_SERVICE = "/fr3_vla_pi05_leader/start_inference"
STOP_INFERENCE_SERVICE = "/fr3_vla_pi05_leader/stop_inference"
GET_STATUS_SERVICE = "/fr3_vla_pi05_leader/get_status"

# ``state`` reported by get_status for run states without a higher-priority condition.
_MODE_STATES = {
    RunState.HOMING: "homing",
    RunState.STARTING: "starting",
    RunState.ENGAGING: "starting",
    RunState.STOPPING: "stopping",
    RunState.RECOVERING: "recovering",
    RunState.PAUSED: "paused",
}


class Operator:
    """Start, stop, pause, home, open the gripper and recover FCI on request.

    Motions run on worker threads; ``state`` and ``event`` report progress to the
    console and to the ``get_status`` service. The runtime starts disarmed: inference
    only runs after an explicit start (console key or ``start_inference``).
    """

    def __init__(self, node, controller, args) -> None:
        self.node = node
        self.controller = controller
        self.dry_run = bool(args.dry_run)
        self.duration_s = max(0.0, float(args.duration))
        self.dump_dir = Path(args.dump_dir)
        self.auto_home = not self.dry_run

        self.state = RunState.LOADING
        self.busy = False
        self.engaged = False
        self.event = "Loading model..."
        self.quit_requested = False
        self._svc_lock = threading.Lock()
        self._operation_worker: threading.Thread | None = None
        self._stop_worker: threading.Thread | None = None
        self._stopping = False
        self._stop_error = ""

        controller.load_model_async(self._on_model_loaded)
        self.register_mode_services()

    def _on_model_loaded(self) -> None:
        self.state = RunState.IDLE
        if self.controller.model_load_error:
            self.event = f"Model loading failed: {self.controller.model_load_error}"
        else:
            self.event = "Model ready; disarmed. Explicit start request required"

    def _spawn(self, target, name: str) -> None:
        self._operation_worker = threading.Thread(target=target, name=name, daemon=True)
        self._operation_worker.start()

    # ── mode-orchestrator services (start=r, stop=e/Space, status) ───────────
    def register_mode_services(self) -> None:
        """Expose the start/stop controls as services the demo mode orchestrator calls."""
        group = ReentrantCallbackGroup()
        self.node.create_service(
            Trigger, START_INFERENCE_SERVICE, self._srv_start_inference, callback_group=group)
        self.node.create_service(
            Trigger, STOP_INFERENCE_SERVICE, self._srv_stop_inference, callback_group=group)
        self.node.create_service(
            Trigger, GET_STATUS_SERVICE, self._srv_get_status, callback_group=group)

    def _srv_start_inference(self, request: Trigger.Request,
                             response: Trigger.Response) -> Trigger.Response:
        with self._svc_lock:
            accepted = self.start()
        response.success = accepted
        response.message = self.event if accepted else f"start rejected: {self.event}"
        return response

    def _srv_stop_inference(self, request: Trigger.Request,
                            response: Trigger.Response) -> Trigger.Response:
        with self._svc_lock:
            if self._stop_worker is None or not self._stop_worker.is_alive():
                self._stopping = True
                self.node.cancel_motion()
                self.state = RunState.STOPPING
                self._stop_worker = threading.Thread(
                    target=self.stop, name="StopPolicy", daemon=True,
                )
                self._stop_worker.start()
        response.success = True
        response.message = "Stop accepted; completion is reported by get_status"
        return response

    def _srv_get_status(self, request: Trigger.Request,
                        response: Trigger.Response) -> Trigger.Response:
        response.success = True
        response.message = json.dumps(self._mode_status(), sort_keys=True)
        return response

    def _mode_state(self, state: RunState, running: bool) -> str:
        if self._stop_error or self.controller.model_load_error:
            return "fault"
        if self._stopping:
            return "stopping"
        if state == RunState.LOADING:
            return "loading"
        if running or state == RunState.RUNNING:
            return "running"
        return _MODE_STATES.get(state, "idle")

    def _mode_status(self) -> dict:
        """JSON payload of get_status, read by the demo mode orchestrator."""
        state = self.state
        running = bool(self.controller.running)
        return {
            "state": self._mode_state(state, running),
            "running": running,
            "publishing": bool(self.node.is_publishing()),
            "homing": state == RunState.HOMING,
            "event": self.event,
            "gripper_fault": self.node.gripper_fault(),
            "model_load_error": self.controller.model_load_error,
            "run_error": self.controller.run_error,
            "last_error": self._stop_error or self.controller.model_load_error,
        }

    def _set_state(self, state: RunState) -> None:
        self.state = state

    def _set_event(self, text: str) -> None:
        self.event = text

    # ── start ────────────────────────────────────────────────────────────────
    def _start_blocker(self) -> str | None:
        """Reason why a start request must be rejected, or None."""
        if self.busy or self._stopping:
            return "Finish the current action first"
        if self._stop_error:
            return f"Retry stop before starting: {self._stop_error}"
        if self.state == RunState.LOADING:
            return "Model still loading"
        if self.controller.model is None:
            return f"Model unavailable: {self.controller.model_load_error or 'not loaded'}"
        if self.controller.running:
            return "Inference already running"
        if not self.node.task.strip():
            return "Set a task before starting (press t)"
        if not self.node.observation_ready():
            return "Waiting for arm state + camera frames"
        if not self.dry_run and self.node.standalone_gripper_client_running():
            return "Stop the standalone gripper client before starting Pi0.5"
        return None

    def start(self) -> bool:
        """Home with an open hand, engage the impedance controller and run the policy."""
        blocker = self._start_blocker()
        if blocker is not None:
            self.event = blocker
            return False
        self.busy = True
        self.node.clear_motion_cancel()
        self.state = RunState.STARTING
        self.event = "Homing to start pose with gripper open..."
        self._spawn(self._do_start, "Start")
        return True

    def _do_start(self) -> None:
        started = False
        try:
            started = self._start_sequence()
        except Exception as error:
            self.state = RunState.IDLE
            self.event = f"Policy start failed: {error}"
            self.node.get_logger().error(self.event)
        finally:
            if not started:
                self._rollback_start()
            self.busy = False

    def _start_sequence(self) -> bool:
        if not self.dry_run and not self._prepare_start_pose():
            return False
        if self.node.motion_cancelled:
            return False
        try:
            self.node.seed()
        except RuntimeError as error:
            self.state = RunState.IDLE
            self.event = str(error)
            return False
        if not self.dry_run and not self._engage_leader():
            return False
        if self.node.motion_cancelled:
            return False
        return self.controller.start(self.duration_s, self._set_state, self._set_event)

    def _prepare_start_pose(self) -> bool:
        if not self.node.stop_gripper():
            raise RuntimeError("Previous gripper stop is not confirmed")
        # Return to home with an open hand before engaging the policy.
        self.state = RunState.HOMING
        if not self._home_blocking():
            self.state = RunState.IDLE
            self.event = "Homing before start FAILED; check the arm terminal"
            return False
        # Homing disables/bypasses the PEG; re-enable it before inference
        # so velocity actions are not zeroed by a stale filter.
        if not self.node.ensure_peg_enabled():
            self.state = RunState.IDLE
            self.event = "PEG re-enable after homing FAILED; check the PEG terminal"
            return False
        return True

    def _engage_leader(self) -> bool:
        self.node.activate_gripper()
        self.node.set_publishing(True)
        if self.engaged:
            return True
        self.state = RunState.ENGAGING
        self.event = "Seeding target; engaging impedance controller..."
        time.sleep(0.3)  # let the seed target publish before the switch
        if self.node.motion_cancelled:
            return False
        self.engaged = self.node.engage()
        if not self.engaged:
            self.state = RunState.IDLE
            self.event = "Controller switch to impedance FAILED"
        return self.engaged

    def _rollback_start(self) -> None:
        self.node.stop_gripper()
        if self.engaged and not self.dry_run:
            if self.node.disengage():
                self.engaged = False
            else:
                self.node.get_logger().error("Failed to disengage after rejected start")
        self.node.set_publishing(False)

    # ── stop / pause ─────────────────────────────────────────────────────────
    def stop(self) -> bool:
        """Stop commands without implicitly opening the hand or homing."""
        self.state = RunState.STOPPING
        self._stopping = True
        self._stop_error = ""
        self.node.cancel_motion()
        try:
            worker = self._operation_worker
            if worker is not None and worker.is_alive():
                worker.join(timeout=10.0)
                if worker.is_alive():
                    raise RuntimeError("Motion operation still stopping; handoff refused")
            self.controller.stop(join=True)
            self.controller.finished.clear()
            if not self.node.stop_gripper():
                raise RuntimeError("Gripper stop not confirmed; handoff refused")
            if self.engaged and not self.dry_run:
                if not self.node.disengage():
                    raise RuntimeError("Arm controller handoff failed")
                self.engaged = False
            self.node.set_publishing(False)
            self.state = RunState.IDLE
            self.event = "Stopped; no homing or jaw opening requested"
            return True
        except Exception as error:
            self.event = f"Stop failed: {error}"
            self._stop_error = self.event
            self.node.get_logger().error(self.event)
            return False
        finally:
            self._stopping = False

    def toggle_pause(self) -> None:
        if not self.controller.running:
            self.event = "No active inference to pause"
            return
        paused = self.controller.toggle_pause()
        self.node.pause_gripper(paused)
        self.state = RunState.PAUSED if paused else RunState.RUNNING
        self.event = "Paused (holding)" if paused else "Resumed"

    # ── homing / gripper / FCI ───────────────────────────────────────────────
    def home(self) -> None:
        if self.busy or self._stopping:
            self.event = "Finish the current action before homing"
            return
        if self.controller.running:
            self.controller.stop(join=True)
        if self.dry_run:
            self.event = "Dry-run: homing skipped"
            return
        self.busy = True
        self.node.clear_motion_cancel()
        self.state = RunState.HOMING
        self.event = "Homing FR3 (velocity controller)..."

        def _do_home() -> None:
            try:
                ok = self._home_blocking()
                self.event = "FR3 homed" if ok else "Homing failed; check the arm terminal"
            except Exception as error:
                self.event = f"Homing failed: {error}"
                self.node.get_logger().error(self.event)
            finally:
                self.node.stop_gripper()
                self.busy = False
                self.state = RunState.IDLE

        self._spawn(_do_home, "Home")

    def _home_blocking(self) -> bool:
        """Open the hand, then drive the arm home on the velocity controller."""
        if self.node.motion_cancelled:
            return False
        # Release any grasp before homing so the arm returns with an open hand.
        self.event = "Opening gripper fully before homing..."
        self.node.open_gripper()
        if not self.node.wait_gripper_open(timeout_s=3.0):
            self.node.stop_gripper()
            self.event = "Gripper did not open; homing aborted"
            return False
        if not self.node.stop_gripper() or self.node.motion_cancelled:
            return False
        self.event = "Homing FR3 (velocity controller)..."
        ok = self.node.home_via_velocity()
        self.engaged = False
        try:
            self.node.seed()
        except RuntimeError:
            pass
        if ok:
            # Arm now holds home on the velocity controller; stop driving the
            # impedance leader path so external callers see an idle runtime.
            self.node.set_publishing(False)
        return ok

    def open_gripper(self) -> None:
        if self.controller.running or self.busy or self._stopping:
            self.event = "Stop inference before opening the gripper"
            return
        if self.dry_run:
            self.event = "Dry-run: gripper command suppressed"
            return
        self.busy = True
        self.node.clear_motion_cancel()

        def _open() -> None:
            try:
                self.node.open_gripper()
                opened = self.node.wait_gripper_open()
                self.event = "Gripper open" if opened else "Gripper open timed out"
                if not opened:
                    self.node.get_logger().error(self.event)
            except Exception as error:
                self.event = f"Gripper open failed: {error}"
                self.node.get_logger().error(self.event)
            finally:
                self.node.stop_gripper()
                self.busy = False

        self._spawn(_open, "OpenGripper")

    def recover_fci(self) -> None:
        if self.busy or self._stopping:
            self.event = "Finish the current action before recovering FCI"
            return
        if self.controller.running:
            self.controller.stop(join=True)
        self.controller.finished.clear()
        if self.dry_run:
            self.event = "Dry-run: FCI recovery skipped"
            return
        self.busy = True
        self.state = RunState.RECOVERING
        self.engaged = False
        self.node.set_publishing(False)
        self.event = "Clearing FCI reflex and reactivating hardware..."

        def _do_recovery() -> None:
            ok, message = False, "FCI recovery failed"
            try:
                if not self.node.stop_gripper():
                    raise RuntimeError("Gripper stop is not confirmed")
                ok, message = self.node.recover_fci()
                if ok:
                    message = "FCI recovered; explicit start required to engage"
            except Exception as error:
                ok, message = False, f"FCI recovery failed: {error}"
            finally:
                if not ok:
                    self.node.set_publishing(False)
                    self.engaged = False
                self.busy = False
                self.state = RunState.IDLE
                self.event = message

        self._spawn(_do_recovery, "FCIRecovery")

    # ── run settings ─────────────────────────────────────────────────────────
    def set_task(self, task: str) -> None:
        self.node.task = task
        self.event = f"Task set to: {self.node.task or '(empty)'}"

    def set_duration(self, text: str) -> None:
        """Set the run duration in seconds from operator text; 0 runs until stopped."""
        try:
            value = float(text)
        except ValueError:
            self.event = "Invalid duration; keeping previous value"
            return
        if value < 0.0:
            self.event = "Duration must be >= 0"
            return
        self.duration_s = value
        self.event = f"Duration set to: {self.duration_s:.1f}s"

    def toggle_auto_home(self) -> None:
        self.auto_home = not self.auto_home
        self.event = f"Auto-home after run: {'on' if self.auto_home else 'off'}"

    def dump_observation(self) -> None:
        self.event = f"Saved observation frames: {self.node.dump_observation(self.dump_dir)}"

    def nudge_threshold(self, delta: float) -> None:
        value = self.controller.adjust_threshold(delta)
        est = self.controller.replan_estimate()
        est_text = "" if est is None else f" (~{est:.1f} Hz)"
        self.event = f"request_threshold = {value:.2f}{est_text}"

    def nudge_speed(self, delta: float) -> None:
        self.event = f"speed_scale = {self.node.adjust_speed(delta):.2f}"

    # ── lifecycle ────────────────────────────────────────────────────────────
    def poll_finished(self) -> None:
        """Handle a run that ended on its own: stop on errors, else optionally auto-home."""
        if (not self._stopping and self.controller.finished.is_set()
                and not self.controller.running):
            self.controller.finished.clear()
            if self.node.gripper_fault() or self.controller.run_error:
                self.stop()
                self.event = self.node.gripper_fault() or self.controller.run_error
            elif self.state != RunState.HOMING and self.auto_home and not self.dry_run:
                self.home()

    def quit(self) -> None:
        stop_worker = self._stop_worker
        if stop_worker is not None and stop_worker.is_alive():
            stop_worker.join(timeout=10.0)
            if stop_worker.is_alive():
                self.node.get_logger().error("Stop worker still active during shutdown")
                self.quit_requested = True
                return
        if not self.stop():
            self.node.get_logger().error(
                "Exiting with unconfirmed stop; controller guards remain active"
            )
        self.quit_requested = True
