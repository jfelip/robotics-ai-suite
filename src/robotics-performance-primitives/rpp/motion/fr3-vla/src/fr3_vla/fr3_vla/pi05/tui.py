# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Interactive operator console (rich) of the Pi0.5 runtime."""

from __future__ import annotations

import select
import sys
import termios
import time
from enum import Enum

import rclpy
from rich import box
from rich.console import Group
from rich.live import Live
from rich.panel import Panel
from rich.table import Table
from rich.text import Text

from fr3_vla.pi05.operator_control import Operator
from fr3_vla.pi05.run_state import RunState

ENTER_KEYS = (10, 13)
BACKSPACE_KEYS = (8, 127)
ESC = 27

_STATE_STYLES = {
    RunState.RUNNING: "green",
    RunState.PAUSED: "yellow",
    RunState.HOMING: "yellow",
    RunState.ENGAGING: "yellow",
    RunState.STARTING: "yellow",
    RunState.STOPPING: "yellow",
    RunState.RECOVERING: "yellow",
    RunState.LOADING: "cyan",
    RunState.IDLE: "grey50",
}

_CONTROLS = (
    "r/Enter: engage+start | e/Space: stop | p: pause | h: home | "
    "g: open gripper | f: recover FCI | +/-: replan rate | [ / ]: speed | "
    "i: dump obs | t: task | d: duration | a: auto-home | q: quit"
)


class RawTerminal:
    """Read single keystrokes while preserving the terminal on exit."""

    def __init__(self) -> None:
        self._old = None

    def enable(self) -> bool:
        if not sys.stdin.isatty():
            return False
        try:
            self._old = termios.tcgetattr(sys.stdin.fileno())
            s = termios.tcgetattr(sys.stdin.fileno())
            s[3] &= ~(termios.ICANON | termios.ECHO | termios.IEXTEN)
            s[0] &= ~(termios.IXON | termios.ICRNL)
            s[6][termios.VMIN] = 0
            s[6][termios.VTIME] = 0
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, s)
            return True
        except termios.error:
            return False

    def restore(self) -> None:
        if self._old is not None:
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSANOW, self._old)
            except termios.error:
                pass
            self._old = None

    def read_byte(self) -> int | None:
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not readable:
            return None
        data = sys.stdin.buffer.read(1)
        return data[0] if data else None


class EditField(Enum):
    """Console field being edited, if any."""

    NONE = "none"
    TASK = "task"
    DURATION = "duration"


class OperatorConsole:
    """Key bindings, task/duration editing and the live panel of an :class:`Operator`."""

    def __init__(self, operator: Operator) -> None:
        self.operator = operator
        self.edit_field = EditField.NONE
        self._edit_buffer = ""
        self._bindings = self._key_bindings()

    def _key_bindings(self) -> dict:
        op = self.operator
        actions = (
            ("qQ", op.quit),
            ("rR", op.start),
            ("eE ", op.stop),
            ("pP", op.toggle_pause),
            ("hH", op.home),
            ("gG", op.open_gripper),
            ("fF", op.recover_fci),
            ("tT", lambda: self.begin_edit(EditField.TASK)),
            ("dD", lambda: self.begin_edit(EditField.DURATION)),
            ("aA", op.toggle_auto_home),
            ("iI", op.dump_observation),
            ("+=", lambda: op.nudge_threshold(+0.05)),
            ("-_", lambda: op.nudge_threshold(-0.05)),
            ("]", lambda: op.nudge_speed(+0.05)),
            ("[", lambda: op.nudge_speed(-0.05)),
        )
        bindings = {ord(char): action for chars, action in actions for char in chars}
        bindings.update({key: op.start for key in ENTER_KEYS})
        return bindings

    def run(self, terminal: RawTerminal) -> None:
        """Process keys and refresh the panel until ROS shuts down or the operator quits."""
        with Live(self.render(), refresh_per_second=10, screen=True, transient=False) as live:
            while rclpy.ok() and not self.operator.quit_requested:
                key = terminal.read_byte()
                if key is not None:
                    self.handle_key(key)
                self.operator.poll_finished()
                live.update(self.render())
                time.sleep(0.03)

    # ── input ────────────────────────────────────────────────────────────────
    def handle_key(self, key: int) -> None:
        if self.edit_field != EditField.NONE:
            self.handle_edit_key(key)
            return
        action = self._bindings.get(key)
        if action is not None:
            action()

    def begin_edit(self, field: EditField) -> None:
        if self.operator.controller.running:
            self.operator.event = "Stop inference before editing"
            return
        self.edit_field = field
        if field == EditField.TASK:
            self._edit_buffer = self.operator.node.task
            self.operator.event = "Edit task, then Enter (Esc cancels)"
        else:
            self._edit_buffer = f"{self.operator.duration_s:g}"
            self.operator.event = "Edit duration seconds, then Enter (Esc cancels)"

    def handle_edit_key(self, key: int) -> None:
        if key == ESC:
            self.edit_field = EditField.NONE
            self._edit_buffer = ""
            self.operator.event = "Edit cancelled"
        elif key in ENTER_KEYS:
            self._commit_edit()
        elif key in BACKSPACE_KEYS:
            self._edit_buffer = self._edit_buffer[:-1]
        elif 32 <= key < 127:
            self._edit_buffer += chr(key)

    def _commit_edit(self) -> None:
        field = self.edit_field
        buffer = self._edit_buffer.strip()
        self.edit_field = EditField.NONE
        self._edit_buffer = ""
        if field == EditField.TASK:
            self.operator.set_task(buffer)
        elif field == EditField.DURATION:
            self.operator.set_duration(buffer)

    # ── rendering ────────────────────────────────────────────────────────────
    def render(self) -> Group:
        op = self.operator
        style = _STATE_STYLES.get(op.state, "grey50")
        return Group(
            Panel(self._summary(style), title="FR3 Pi0.5 operator", border_style=style),
            self._metrics(),
            Panel(self._cameras(), title="Cameras", border_style="blue"),
            Panel(Text(op.event), title="Status", border_style="blue"),
            Text(_CONTROLS, style="bold"),
        )

    def _summary(self, style: str) -> Table:
        op = self.operator
        controller = op.controller
        status = "BUSY" if op.busy else op.state.name
        if self.edit_field == EditField.TASK:
            task_display = self._edit_buffer
        else:
            task_display = op.node.task or "(empty)"
        if self.edit_field == EditField.DURATION:
            duration_display = self._edit_buffer
        else:
            duration_display = f"{op.duration_s:.1f}s" if op.duration_s > 0.0 else "until stop"
        chunk = controller.chunk_size
        model_detail = f"{controller.device}" + (f", chunk {chunk}" if chunk else ", loading...")
        model_style = "cyan" if controller.model is not None else "yellow"

        summary = Table.grid(expand=True)
        summary.add_column()
        summary.add_column(justify="right")
        summary.add_row(Text(status, style=f"bold {style}"), f"state: {op.state.value}")
        summary.add_row(Text(f"model: {controller.model_name}", style=model_style), model_detail)
        summary.add_row(f"task: {task_display}", f"duration: {duration_display}")
        summary.add_row(
            f"engaged: {'yes' if op.engaged else 'no'}" + (" (dry-run)" if op.dry_run else ""),
            f"auto-home: {'on' if op.auto_home else 'off'}",
        )
        summary.add_row(f"gripper: {op.node.gripper_display()}", f"last: {controller.last_result}")
        return summary

    def _metrics(self) -> Table:
        controller = self.operator.controller
        node = self.operator.node
        mean_latency, hz = controller.latency_stats()
        est = controller.replan_estimate()
        threshold_text = f"{controller.request_threshold:.2f}" + (
            "" if est is None else f"  (~{est:.1f} Hz)"
        )
        metrics = Table(box=box.SIMPLE_HEAVY, expand=True)
        metrics.add_column("Metric", style="cyan")
        metrics.add_column("Value", justify="right")
        metrics.add_row(
            "inference latency", "--" if mean_latency is None else f"{mean_latency:.0f} ms"
        )
        metrics.add_row("replan rate", "--" if hz is None else f"{hz:.1f} Hz")
        metrics.add_row("request threshold (+/-)", threshold_text)
        metrics.add_row("speed scale ([ / ])", f"{node.speed_scale:.2f}x")
        metrics.add_row("action mode", node.action_mode_display)
        metrics.add_row("PEG filter", node.peg_filter_status())
        metrics.add_row("inferences", str(controller.inference_count))
        metrics.add_row("steps", str(controller.steps))
        metrics.add_row(
            "queue / holds / stale",
            f"{controller.queue_remaining} / {controller.holds} / {controller.stale_ticks}",
        )
        auto_complete = controller.auto_complete_display()
        if auto_complete is not None:
            metrics.add_row("auto-complete", auto_complete)
        return metrics

    def _cameras(self) -> Table:
        cameras = Table.grid(expand=True)
        cameras.add_column()
        for key, fresh, age in self.operator.node.camera_status():
            age_text = "no frames" if age is None else f"{age * 1000:.0f} ms ago"
            cameras.add_row(Text(
                f"{key}: {'OK' if fresh else 'STALE'} ({age_text})",
                style="green" if fresh else "red",
            ))
        return cameras
