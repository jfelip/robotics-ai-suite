# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Recovery from a Franka FCI reflex through the ROS 2 command line tools."""

from __future__ import annotations

import subprocess
import time

_FRESH_STATE_TIMEOUT_S = 5.0


class _RecoveryStageFailed(Exception):
    """A recovery command exited with an error; the message is reported verbatim."""


class FciRecoveryMixin:
    """Clear an FCI error and reactivate the hardware component.

    Runs the Franka ``ErrorRecovery`` action and ``ros2 control
    set_hardware_component_state ... active``, then waits for a fresh joint state. Uses
    the host's ``_lock``, ``_arm_state_monotonic`` and ``_controller_manager``.
    """

    def _init_fci_recovery(self, cfg: dict) -> None:
        self._fci_recovery_action = str(cfg["fci_recovery_action"])
        self._hardware_component = str(cfg["hardware_component"])
        self._fci_recovery_timeout_s = float(cfg.get("fci_recovery_timeout_s", 15.0))

    def recover_fci(self) -> tuple[bool, str]:
        """Return whether the hardware is active again, with a status message."""
        try:
            self._run_recovery_stage(
                "FCI error recovery",
                [
                    "ros2", "action", "send_goal",
                    self._fci_recovery_action,
                    "franka_msgs/action/ErrorRecovery", "{}",
                ],
            )
            with self._lock:
                baseline = self._arm_state_monotonic
            self._run_recovery_stage(
                "hardware activation",
                [
                    "ros2", "control", "set_hardware_component_state",
                    self._hardware_component, "active",
                    "-c", self._controller_manager,
                ],
            )
        except _RecoveryStageFailed as error:
            return False, str(error)
        except subprocess.TimeoutExpired as error:
            return False, f"{error.cmd[1]} timed out"
        except OSError as error:
            return False, f"failed to run ROS recovery command: {error}"
        return self._wait_for_fresh_arm_state(baseline)

    def _run_recovery_stage(self, stage: str, command: list[str]) -> None:
        result = subprocess.run(
            command,
            check=False,
            capture_output=True,
            text=True,
            timeout=self._fci_recovery_timeout_s,
        )
        if result.returncode != 0:
            text = (result.stderr or result.stdout or "").strip().splitlines()
            reason = text[-1] if text else "unknown error"
            raise _RecoveryStageFailed(f"{stage} failed: {reason}")

    def _wait_for_fresh_arm_state(self, baseline: float) -> tuple[bool, str]:
        deadline = time.monotonic() + _FRESH_STATE_TIMEOUT_S
        while time.monotonic() < deadline:
            with self._lock:
                if self._arm_state_monotonic > baseline:
                    return True, "FCI recovered; hardware active"
            time.sleep(0.05)
        return False, "hardware activated but no fresh joint state arrived"
