# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Pi0.5 model loading and the policy control loop."""

from __future__ import annotations

import json
import os
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from physicalai.inference.model import InferenceModel
from physicalai.runtime._action_queue import ChunkedActionQueue
from physicalai.runtime.execution import AsyncExecution, SyncExecution

from fr3_vla.completion import CompletionDetector
from fr3_vla.pi05.chunk_view import ChunkViewPublisher
from fr3_vla.pi05.observation import declared_state_dim
from fr3_vla.pi05.run_state import RunState
from fr3_vla.pi05.tokenizer import cap_and_cache_tokenizer

try:
    from physicalai.runtime.smoothers import LerpSmoother
except Exception:  # pragma: no cover - optional
    LerpSmoother = None


class _TimedModel:
    """Wrap an InferenceModel to record per-call latency for the operator panel."""

    def __init__(self, model: InferenceModel, sink, chunk_sink=None) -> None:
        self._model = model
        self._sink = sink
        self._chunk_sink = chunk_sink

    def predict_action_chunk(self, observation: dict) -> np.ndarray:
        t0 = time.perf_counter()
        out = self._model.predict_action_chunk(observation)
        self._sink((time.monotonic(), (time.perf_counter() - t0) * 1000.0))
        if self._chunk_sink is not None:
            self._chunk_sink(out)
        return out

    def __getattr__(self, name):
        return getattr(self._model, name)


class _CompletionMonitor:
    """Pick-and-place completion detection with its diagnostics trail.

    Transitions and a 1 Hz heartbeat go to the ROS log and are appended to a file that
    stays tailable while the TUI owns the terminal.
    """

    def __init__(self, detector: CompletionDetector, node, log_path: str) -> None:
        self.detector = detector
        self._node = node
        self._log_path = log_path
        self._last_heartbeat = 0.0

    def log(self, msg: str) -> None:
        try:
            with open(self._log_path, "a", encoding="utf-8") as handle:
                handle.write(f"{time.strftime('%H:%M:%S')} {msg}\n")
        except OSError:
            pass

    def check(self) -> bool:
        """Feed the measured gripper and joints to the detector; True once complete."""
        grip_norm, arm_q = self._node.completion_snapshot()
        if arm_q is None:
            return False
        done = self.detector.update(grip_norm, arm_q)
        now = time.monotonic()
        for msg in self.detector.drain_events():
            self._node.get_logger().info(f"[auto-complete] {msg}")
            self.log(f"{msg}  grip={grip_norm:.2f}")
        if now - self._last_heartbeat >= 1.0:  # heartbeat so a stalled FSM is visible
            self._last_heartbeat = now
            heartbeat = f"{self.detector.metrics()} grip={grip_norm:.2f}"
            self._node.get_logger().info(f"[auto-complete] {heartbeat}")
            self.log(heartbeat)
        return done


class InferenceController:
    """Owns the model, the inference worker thread, and its live statistics."""

    def __init__(self, node, args, cfg: dict) -> None:
        self.node = node
        self._model_dir = args.model
        self._device = args.device
        self._fps = float(cfg["fps"])
        self._request_threshold = float(cfg.get("request_threshold", 0.5))
        self._execution_kind = args.execution
        # Pick-and-place completion detection; the operator then auto-homes.
        self._auto_complete = bool(getattr(args, "auto_complete", True))
        self._ac_cfg = dict(cfg.get("auto_complete", {}))
        self._ac_log_path = str(self._ac_cfg.get("log_file", "/tmp/pi05_autocomplete.log"))
        self.model: _TimedModel | None = None
        self._execution = None
        self._queue: ChunkedActionQueue | None = None
        self._worker: threading.Thread | None = None
        self._stop = threading.Event()
        self._paused = threading.Event()
        self._detector: CompletionDetector | None = None
        self._chunk_view = ChunkViewPublisher(
            node, cfg.get("chunk_view"), len(cfg["arm_joints"])
        )

        self._latency: deque[tuple[float, float]] = deque()
        self._latency_lock = threading.Lock()
        self._latency_window_s = float(args.latency_window_s)
        self._latency_log_path = os.environ.get("RPP_VLA_LATENCY_LOG") or None
        self.steps = 0
        self.holds = 0
        self.stale_ticks = 0
        self.last_result = "--"
        self.finished = threading.Event()
        self.model_load_error: str | None = None
        self.run_error: str | None = None

    def _publish_chunk(self, chunk) -> None:
        self._chunk_view.publish(chunk, self.node.speed_scale)

    # ── model loading (background) ───────────────────────────────────────────
    def load_model_async(self, on_done) -> None:
        def _load():
            try:
                model = InferenceModel.load(self._model_dir, device=self._device)
                cap_and_cache_tokenizer(model)
                self.node.model_state_dim = declared_state_dim(
                    self._model_dir, self.node.model_state_dim)
                self.model = _TimedModel(model, self._record_latency, self._publish_chunk)
            except Exception as error:
                self.model_load_error = str(error)
                self.node.get_logger().error(f"Model loading failed: {error}")
            finally:
                on_done()

        threading.Thread(target=_load, name="ModelLoader", daemon=True).start()

    # ── statistics ───────────────────────────────────────────────────────────
    def _trim_latency_locked(self, now: float) -> None:
        cutoff = now - self._latency_window_s
        while self._latency and self._latency[0][0] < cutoff:
            self._latency.popleft()

    def _record_latency(self, sample: tuple[float, float]) -> None:
        with self._latency_lock:
            self._latency.append(sample)
            self._trim_latency_locked(sample[0])
        if self._latency_log_path:
            rec = {
                "epoch_s": round(time.time(), 4),
                "infer_ms": round(float(sample[1]), 3),
                "step": int(self.steps),
                "holds": int(self.holds),
                "stale_ticks": int(self.stale_ticks),
                "queue_remaining": int(self.queue_remaining),
                "chunk_size": int(self.chunk_size),
                "request_threshold": float(self._request_threshold),
                "fps": float(self._fps),
                "device": str(self._device),
            }
            try:
                with open(self._latency_log_path, "a", encoding="utf-8") as handle:
                    handle.write(json.dumps(rec) + "\n")
            except OSError:
                pass

    def latency_stats(self) -> tuple[float | None, float | None]:
        """Mean inference latency (ms) and inference rate (Hz) over the latency window."""
        now = time.monotonic()
        with self._latency_lock:
            self._trim_latency_locked(now)
            samples = [v for _, v in self._latency]
        if not samples:
            return None, None
        return sum(samples) / len(samples), len(samples) / self._latency_window_s

    @property
    def inference_count(self) -> int:
        return getattr(self._execution, "inference_count", 0)

    @property
    def queue_remaining(self) -> int:
        return self._queue.remaining if self._queue is not None else 0

    @property
    def request_threshold(self) -> float:
        return self._request_threshold

    @property
    def chunk_size(self) -> int:
        return getattr(self._execution, "chunk_size", 0) if self._execution is not None else 0

    @property
    def model_name(self) -> str:
        return Path(str(self._model_dir)).name

    @property
    def device(self) -> str:
        return str(self._device)

    def adjust_threshold(self, delta: float) -> float:
        """Nudge the replan threshold and apply it live to a running executor."""
        self._request_threshold = float(
            min(0.95, max(0.05, round(self._request_threshold + delta, 2)))
        )
        ex = self._execution
        if ex is not None and getattr(ex, "chunk_size", 0):
            ex._threshold_frac = self._request_threshold
            ex._threshold_count = max(1, int(ex.chunk_size * self._request_threshold))
        return self._request_threshold

    def replan_estimate(self) -> float | None:
        """Estimated replan Hz = fps/(chunk*(1-thr)), capped at 1/latency."""
        cs = self.chunk_size
        if not cs:
            return None
        thr = self._request_threshold
        base = self._fps / (cs * (1.0 - thr)) if thr < 1.0 else float("inf")
        mean_latency, _ = self.latency_stats()
        if mean_latency and mean_latency > 0:
            return min(base, 1000.0 / mean_latency)
        return base

    @property
    def running(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def auto_complete_display(self) -> str | None:
        if not self._auto_complete:
            return None
        d = self._detector
        if d is None:
            return "armed (waiting for run)"
        m = d.metrics()
        return (
            f"{m['state']} carry~{m['carry_dist_max']:.2f} vema~{m['speed_ema']:.3f} "
            f"| {d.last_event}"
        )

    # ── run control ──────────────────────────────────────────────────────────
    def start(self, duration_s: float, on_state, on_event) -> bool:
        if self.model is None:
            on_event("Model still loading; wait a moment")
            return False
        if self.running:
            on_event("Inference already running")
            return False
        self._stop.clear()
        self.run_error = None
        self._paused.clear()
        self.finished.clear()
        self.steps = 0
        self.holds = 0
        self.stale_ticks = 0
        self._worker = threading.Thread(
            target=self._run, args=(duration_s, on_state, on_event),
            name="InferenceLoop", daemon=True,
        )
        self._worker.start()
        return True

    def toggle_pause(self) -> bool:
        """Pause or resume the policy; return whether it is now paused."""
        if self._paused.is_set():
            self._paused.clear()
            return False
        self._paused.set()
        return True

    def stop(self, join: bool = True) -> None:
        self._stop.set()
        if join and self._worker is not None:
            self._worker.join(timeout=self.node.gripper_stop_timeout_s + 5.0)
            if self._worker.is_alive():
                raise RuntimeError("Inference worker did not stop; ownership cannot be released")
        self._worker = None

    def _make_queue(self) -> ChunkedActionQueue:
        if LerpSmoother is not None:
            try:
                return ChunkedActionQueue(smoother=LerpSmoother(duration_frames=5))
            except Exception:
                pass
        return ChunkedActionQueue()

    def _run(self, duration_s: float, on_state, on_event) -> None:
        try:
            self._start_execution(on_state, on_event)
            self._control_loop(duration_s, on_event)
            self.last_result = (
                f"steps={self.steps} inferences={self.inference_count} "
                f"holds={self.holds} stale={self.stale_ticks}"
            )
        except Exception as error:  # noqa: BLE001 - surface any failure to the panel
            self.run_error = str(error)
            self.last_result = f"error: {error}"
            on_event(f"Inference error: {error}")
        finally:
            self._finish_run(on_state)

    def _start_execution(self, on_state, on_event) -> None:
        execution_type = AsyncExecution if self._execution_kind == "async" else SyncExecution
        self._execution = execution_type(request_threshold=self._request_threshold)
        self._queue = self._make_queue()
        self._execution.start(self.model, self._queue)
        on_state(RunState.STARTING)
        self._execution.warmup(self.node.build_model_input(self.node.get_observation()))
        on_state(RunState.RUNNING)
        on_event("Inference running; press e/Space to stop")

    def _make_completion_monitor(self) -> _CompletionMonitor | None:
        if not self._auto_complete:
            self._detector = None
            return None
        self._detector = CompletionDetector(self._ac_cfg, fps=self._fps)
        monitor = _CompletionMonitor(self._detector, self.node, self._ac_log_path)
        monitor.log(f"auto-complete armed: {self._ac_cfg}")
        return monitor

    def _control_loop(self, duration_s: float, on_event) -> None:
        goal_time = 1.0 / self._fps
        monitor = self._make_completion_monitor()
        step = 0
        while not self._stop.is_set() and rclpy.ok():
            fault = self.node.gripper_fault()
            if fault and not self.node.dry_run:
                raise RuntimeError(f"Gripper fault: {fault}")
            if duration_s > 0.0 and step * goal_time >= duration_s:
                on_event(f"Reached duration {duration_s:.1f}s")
                break
            loop_start = time.perf_counter()
            if not self._tick(goal_time):
                continue
            if monitor is not None and monitor.check():
                on_event("Task complete (pick-place detected); finishing run")
                break
            step += 1
            self.steps = step
            sleep_time = goal_time - (time.perf_counter() - loop_start)
            if sleep_time > 0:
                time.sleep(sleep_time)

    def _tick(self, goal_time: float) -> bool:
        """Apply one queued action; False when paused or the observation is stale."""
        if self._paused.is_set():
            time.sleep(goal_time)
            return False
        try:
            obs = self.node.get_observation()
        except ConnectionError:
            self.stale_ticks += 1
            time.sleep(goal_time)
            return False
        self._execution.maybe_request(self.node.build_model_input(obs))
        action = self._queue.pop()
        if action is None:
            self.holds += 1
        else:
            self.node.send_action(action)
        return True

    def _finish_run(self, on_state) -> None:
        if self._execution is not None:
            try:
                self._execution.stop()
            except Exception as error:
                self.node.get_logger().error(f"Inference shutdown failed: {error}")
        if not self.node.stop_gripper():
            self.node.get_logger().error("Gripper stop not confirmed after inference")
        on_state(RunState.IDLE)
        self.finished.set()
