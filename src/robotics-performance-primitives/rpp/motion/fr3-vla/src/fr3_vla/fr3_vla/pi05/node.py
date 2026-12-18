# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""ROS 2 node of the Pi0.5 leader runtime."""

from __future__ import annotations

import threading
import time
from pathlib import Path

import numpy as np
from physicalai.capture.frame import Frame
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, JointState

from fr3_vla.pi05.controllers import ControllerSwitchingMixin
from fr3_vla.pi05.fci_recovery import FciRecoveryMixin
from fr3_vla.pi05.gripper import DirectGripperMixin
from fr3_vla.pi05.homing import HomingMixin
from fr3_vla.pi05.leader import LeaderTargetMixin
from fr3_vla.pi05.observation import (
    TORCH_AVAILABLE,
    LeaderObservation,
    decode_compressed_image,
    decode_raw_image,
    model_image_inputs,
    write_observation,
)
from fr3_vla.pi05.peg import PegFilterMixin

# The exported Pi0.5 model takes its state padded to this width and returns actions of the same
# width, unless its package declares another state size (see declared_state_dim). The robot
# uses the first values only: 7 joints and the gripper.
MODEL_STATE_DIM = 32


class Pi05LeaderRuntime(
    DirectGripperMixin,
    LeaderTargetMixin,
    PegFilterMixin,
    ControllerSwitchingMixin,
    HomingMixin,
    FciRecoveryMixin,
    Node,
):
    """Pi0.5 policy acting as the GELLO leader of the FR3 joint impedance controller.

    The node owns the measured robot state and camera frames and composes the actuation
    mixins: leader target, PEG filter, direct gripper control, controller switching,
    homing and FCI recovery. State shared with worker threads is guarded by ``_lock``;
    ``_motion_cancel`` aborts homing, gripper waits and policy actions.
    """

    def __init__(self, cfg: dict, task: str, dry_run: bool) -> None:
        super().__init__("pi05_leader_runtime")
        self.task = task
        # Width the state is padded to; set from the model package once it is loaded.
        self.model_state_dim = MODEL_STATE_DIM
        self._dry_run = dry_run
        self._lock = threading.Lock()
        self._motion_cancel = threading.Event()
        self._arm_q: np.ndarray | None = None
        self._arm_dq: np.ndarray | None = None
        self._arm_state_monotonic = 0.0
        self._frames: dict[str, Frame] = {}
        self._frame_stamp: dict[str, float] = {}
        self._init_observation(cfg)
        self._init_leader(cfg)
        self._init_peg(cfg)
        self._init_controllers(cfg)
        self._init_homing(cfg)
        self._init_fci_recovery(cfg)
        self._init_gripper(cfg)
        self.create_subscription(
            JointState, str(cfg["arm_state_topic"]), self._on_arm, qos_profile_sensor_data
        )
        transport = str(cfg.get("image_transport", "shm"))
        if transport not in ("shm", "image", "compressed"):
            raise ValueError("image_transport must be 'shm', 'image' or 'compressed'")
        if transport == "image":
            for key, topic in cfg["image_topics"].items():
                self.create_subscription(
                    Image, str(topic), self._make_raw_image_cb(str(key)), qos_profile_sensor_data
                )
        else:
            for key, topic in cfg["cameras"].items():
                self.create_subscription(
                    CompressedImage, str(topic), self._make_image_cb(str(key)),
                    qos_profile_sensor_data,
                )
        self._start_leader_timer()

    def _init_observation(self, cfg: dict) -> None:
        self._arm_joints: list[str] = list(cfg["arm_joints"])
        self._n = len(self._arm_joints)
        # Required by the runtime schema, although the hand is driven by the gripper node.
        list(cfg["finger_joints"])
        self._camera_keys: list[str] = list(cfg["cameras"].keys())
        # Cameras whose decoded payload is already RGB (skip BGR->RGB). Must match the
        # converter's --no-bgr-flip used to build the training dataset.
        self._no_bgr_flip: set[str] = set(cfg.get("no_bgr_flip", []) or [])
        self._img_h = int(cfg["image_height"])
        self._img_w = int(cfg["image_width"])
        self._camera_stale_s = float(cfg["camera_stale_timeout_s"])
        # Pre-letterbox frames to the model size with the training torch resize so the
        # export's cv2 resize is skipped (inference image == training image bit-for-bit).
        if cfg.get("align_resize", True) and not TORCH_AVAILABLE:
            raise RuntimeError("Training-compatible image resize requires Torch")
        self._align_resize = bool(cfg.get("align_resize", True))
        self._model_image_size = int(cfg.get("model_image_size", 224))

    # ── state shared with the operator ───────────────────────────────────────
    @property
    def dry_run(self) -> bool:
        return self._dry_run

    def cancel_motion(self) -> None:
        """Abort homing, gripper waits and policy actions until cleared."""
        self._motion_cancel.set()

    def clear_motion_cancel(self) -> None:
        self._motion_cancel.clear()

    @property
    def motion_cancelled(self) -> bool:
        return self._motion_cancel.is_set()

    # ── ROS callbacks ────────────────────────────────────────────────────────
    def _on_arm(self, msg: JointState) -> None:
        idx = {n: i for i, n in enumerate(msg.name)}
        try:
            q = np.array([msg.position[idx[j]] for j in self._arm_joints], dtype=np.float64)
        except (KeyError, IndexError):
            return
        try:
            dq = np.array([msg.velocity[idx[j]] for j in self._arm_joints], dtype=np.float64)
        except (KeyError, IndexError):
            dq = None
        with self._lock:
            self._arm_q = q
            self._arm_dq = dq
            self._arm_state_monotonic = time.monotonic()
        self._relay_arm_state_to_peg(msg)

    def _make_raw_image_cb(self, key: str):
        def _cb(msg: Image) -> None:
            rgb = decode_raw_image(msg, self._img_w, self._img_h)
            if rgb is None:
                return
            frame = Frame(data=rgb, timestamp=time.monotonic(), sequence=msg.header.stamp.sec)
            with self._lock:
                self._frames[key] = frame
                self._frame_stamp[key] = time.monotonic()

        return _cb

    def _make_image_cb(self, key: str):
        flip = key not in self._no_bgr_flip

        def _cb(msg: CompressedImage) -> None:
            rgb = decode_compressed_image(msg.data, self._img_w, self._img_h, flip)
            if rgb is None:
                return
            frame = Frame(data=rgb, timestamp=time.monotonic(), sequence=msg.header.stamp.sec)
            with self._lock:
                self._frames[key] = frame
                self._frame_stamp[key] = time.monotonic()

        return _cb

    # ── readiness / status ───────────────────────────────────────────────────
    def _camera_age_locked(self, key: str, now: float) -> float | None:
        stamp = self._frame_stamp.get(key)
        return None if stamp is None else now - stamp

    def camera_status(self) -> list[tuple[str, bool, float | None]]:
        """(camera key, frame is fresh, frame age in seconds) for every camera."""
        now = time.monotonic()
        out: list[tuple[str, bool, float | None]] = []
        with self._lock:
            for key in self._camera_keys:
                age = self._camera_age_locked(key, now)
                fresh = age is not None and age <= self._camera_stale_s
                out.append((key, fresh, age))
        return out

    def observation_ready(self) -> bool:
        now = time.monotonic()
        with self._lock:
            if self._arm_q is None:
                return False
            if not self._gripper.ready(now):
                return False
            for key in self._camera_keys:
                age = self._camera_age_locked(key, now)
                if age is None or age > self._camera_stale_s:
                    return False
        return True

    def completion_snapshot(self) -> tuple[float, np.ndarray | None]:
        """Thread-safe (measured gripper openness, measured joint positions)."""
        with self._lock:
            q = None if self._arm_q is None else self._arm_q.copy()
            return self._grip_norm, q

    # ── policy observation ───────────────────────────────────────────────────
    def get_observation(self) -> LeaderObservation:
        """Snapshot of state and frames; ConnectionError if any input is stale/missing."""
        now = time.monotonic()
        with self._lock:
            if self._arm_q is None:
                raise ConnectionError("No arm joint state available")
            if not self._gripper.ready(now):
                raise ConnectionError("Gripper feedback stale/missing")
            images: dict[str, Frame] = {}
            for key in self._camera_keys:
                age = self._camera_age_locked(key, now)
                frame = self._frames.get(key)
                if frame is None or age is None or age > self._camera_stale_s:
                    raise ConnectionError(f"Camera '{key}' frame stale/missing")
                images[key] = frame
            state = np.concatenate([self._arm_q, [self._grip_norm]]).astype(np.float32)
        return LeaderObservation(state=state, images=images)

    def build_model_input(self, obs: LeaderObservation) -> dict:
        padded = np.zeros(max(self.model_state_dim, obs.state.size), dtype=np.float32)
        padded[: obs.state.size] = obs.state
        model_input: dict = {"state": np.array([padded], dtype=np.float32)}
        model_input.update(model_image_inputs(
            {key: frame.data for key, frame in obs.images.items()},
            self._align_resize,
            self._model_image_size,
        ))
        model_input["task"] = [self.task]
        return model_input

    def dump_observation(self, out_dir: Path) -> str:
        """Save the exact per-camera RGB frames + state the policy consumes, for inspection."""
        try:
            obs = self.get_observation()
        except ConnectionError as error:
            return f"cannot dump: {error}"
        return write_observation(out_dir, obs, self.task)
