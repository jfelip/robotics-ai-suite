# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""The live session: one stack, its monitors, and the cleanup between tests."""

import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from harness.geometry import angle_between
from harness.manipulation import Coordinator, Modes, Vla
from harness.peg import PegMonitor
from harness.perception import EsdfMonitor, compact_tracks, parse_calibration
from harness.ros import RosClient
from harness.scenario import ScenarioRunner, compact_joint_state
from harness.sim import Simulation
from harness.teleop import TeleopDriver, TeleopGains

HOME_TOLERANCE_M = 0.05
# The simulator holds an idle arm on the scene's joint values, which sit up to
# 0.18 rad from the arm under zero commands, so only a larger offset (a flip of
# the arm's null space) leaves the baseline.
HOME_JOINT_TOLERANCE_RAD = 0.25
POSE_RESTORE_M = 0.01
DEFAULT_MODE = 'joint_velocity_esdf'


class SessionDirty(RuntimeError):
    """Cleanup failed: the stack is no longer in its baseline state."""


class Session:
    """Clients and monitors of one live stack, shared by every test of a session."""

    def __init__(self, config: Dict[str, Dict[str, Any]], report_dir: Path,
                 target: str = 'split', camera_transport: str = 'compressed') -> None:
        from physics_sim_interfaces.msg import SimulationStatus  # noqa: PLC0415
        from diagnostic_msgs.msg import DiagnosticArray  # noqa: PLC0415
        from semantic_vision_msgs.msg import MultiviewObjectTrackArray  # noqa: PLC0415
        from sensor_msgs.msg import JointState  # noqa: PLC0415
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy  # noqa: PLC0415

        self.target = target
        self.camera_transport = camera_transport
        # The Compose deployment has no VLA runtime (it is a host stage of the split demo).
        self.has_vla = target == 'split'
        self.limits = config['thresholds']
        self.plans = config['scenarios']
        self.report_dir = report_dir
        topics, sim_cfg = self.plans['topics'], self.plans['sim']
        self.ros = RosClient()
        self.sim = Simulation(self.ros, sim_cfg['namespace'], topics['simulation_state'],
                              sim_cfg['base_link'], sim_cfg['share_dir'])
        self.sim_status = self.ros.record(topics['simulation_status'], SimulationStatus,
                                          maxlen=2000)
        self.peg = PegMonitor(self.ros, topics['peg_diagnostics'], topics['peg_influences'],
                              topics['peg_output'])
        self.joints = self.ros.record(topics['joint_states'], JointState, maxlen=200000,
                                      transform=compact_joint_state)
        self.calibration = self.ros.record(
            topics['calibration_status'], DiagnosticArray, maxlen=2000,
            transform=parse_calibration,
            qos=QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE))
        self.tracks = self.ros.record(topics['tracks'], MultiviewObjectTrackArray,
                                      maxlen=5000, transform=compact_tracks)
        self.esdf = EsdfMonitor(self.ros, topics['esdf'])
        self.tsdf_arrivals = self._arrivals(topics['tsdf'])
        frames = self.plans['frames']
        self.gains = TeleopGains.from_config(self.limits['teleop'])
        self.driver = TeleopDriver(self.ros, topics['twist'], frames['base'], frames['ee'],
                                   self.gains, marker_topic=topics.get('teleop_command'))
        self.peg_enable_service = topics['peg_enable']
        self.runner = ScenarioRunner(self.ros, self.sim, self.peg, self.driver, self.joints,
                                     self.limits['peg'], self.limits['teleop'],
                                     sim_cfg['robot_body'], sim_cfg.get('structural_contacts', []))
        self.modes = Modes(self.ros)
        self.coordinator = Coordinator(self.ros)
        self.vla = Vla(self.ros)
        self.spawned: Dict[str, int] = {}
        self.moved: List[str] = []
        self.initial_poses: Dict[str, Any] = {}
        self.home: Optional[Any] = None
        self.home_joints: Optional[np.ndarray] = None
        self.dirty: Optional[str] = None

    def _arrivals(self, topic: str) -> Any:
        """Arrival times of a TSDF stream, keeping no payload."""
        from tsdf_esdf_msgs.msg import TsdfProduct  # noqa: PLC0415
        return self.ros.record(topic, TsdfProduct, maxlen=20000, transform=lambda _: None)

    def record_camera_color(self, camera: str, maxlen: int = 2000) -> Any:
        """Record colour arrival timestamps on the active camera transport."""
        base_topic = self.plans['cameras']['color_topic'].format(camera=camera)
        if self.camera_transport == 'compressed':
            from sensor_msgs.msg import CompressedImage  # noqa: PLC0415
            return self.ros.record(f'{base_topic}/compressed', CompressedImage,
                                   maxlen=maxlen, transform=lambda _: None)
        from sensor_msgs.msg import Image  # noqa: PLC0415
        return self.ros.record(base_topic, Image, maxlen=maxlen, transform=lambda _: None)

    def close(self) -> None:
        """Release the ROS node."""
        self.ros.close()

    # --- Baseline -------------------------------------------------------------

    def capture_baseline(self) -> None:
        """Record the home pose and the object poses the cleanup restores.

        The baseline is teleop-ready, so PEG is enabled first.
        """
        self.enable_peg(timeout=30.0)
        sample = self.sim.state(timeout=30.0)
        self.initial_poses = {body: next(iter(links.values()))
                              for body, links in sample.links.items() if links}
        self.home = self.ros.wait_for(self._ee_pose_or_none, 30.0)
        if self.home is None:
            raise TimeoutError('no end-effector pose from TF')
        if not self.ros.wait_for(self.joints.latest, 10.0):
            raise TimeoutError('no arm joint states')
        configured = self.plans['sim'].get('home_joints')
        self.home_joints = (np.asarray(configured, float) if configured
                            else self._arm_joints())
        # The calibration status arrives at its own pace; the first baseline
        # check needs a state for every pole camera.
        self.ros.wait_for(lambda: 'NO_STATUS' not in self.cameras_accepted().values(),
                          self.limits['calibration']['reaccept_timeout_s'], period=0.5)

    def _arm_joints(self) -> Optional[np.ndarray]:
        """The newest arm joint positions, or None."""
        latest = self.joints.latest()
        return None if latest is None else np.array(latest[1])

    def joint_offset(self) -> float:
        """Largest arm joint distance from the home joints, in radians."""
        joints = self._arm_joints()
        if joints is None or self.home_joints is None:
            return float('inf')
        return float(np.abs(joints - self.home_joints).max())

    def _ee_pose_or_none(self) -> Optional[Any]:
        try:
            return self.driver.ee_pose()
        except Exception:  # noqa: BLE001 (TF not there yet)
            return None

    def cameras_accepted(self) -> Dict[str, str]:
        """Calibration state of each pole camera."""
        status = self.calibration.latest() or {}
        return {camera: status.get(camera, {}).get('state', 'NO_STATUS')
                for camera in self.plans['cameras']['poles']}

    def camera_truth(self, camera: str, sample: Optional[Any] = None) -> Any:
        """Ground-truth base-frame pose of a pole camera's link (its camera_link)."""
        from harness.sim import find_link  # noqa: PLC0415
        sample = sample or self.sim.state()
        world = find_link(sample, f'{camera}_camera_link')
        if world is None:
            raise KeyError(f'{camera}_camera_link is not in the simulation state')
        return self.sim.in_base(world, sample)

    def camera_accepted_pose(self, camera: str) -> Any:
        """The calibrated base-frame pose of a camera's link frame, from TF."""
        frame = self.plans['cameras']['link_frame'].format(camera=camera)
        return self.ros.lookup(self.plans['frames']['base'], frame)

    def calibration_errors(self) -> Dict[str, Any]:
        """Per pole camera: (position error m, rotation error rad), or the lookup error."""
        sample = self.sim.state()
        errors = {}
        for camera in self.plans['cameras']['poles']:
            try:
                truth = self.camera_truth(camera, sample)
                accepted = self.camera_accepted_pose(camera)
            except Exception as error:  # noqa: BLE001 (reported as a problem)
                errors[camera] = str(error)
                continue
            errors[camera] = (float(np.linalg.norm(accepted[0] - truth[0])),
                              angle_between(accepted[1], truth[1]))
        return errors

    def calibration_consistent(self, scale: float = 1.0) -> bool:
        """Every pole camera's accepted pose within the initial tolerance (times scale)."""
        limits = self.limits['calibration']
        return all(isinstance(e, tuple)
                   and e[0] <= limits['initial_position_tolerance_m'] * scale
                   and e[1] <= limits['initial_rotation_tolerance_rad'] * scale
                   for e in self.calibration_errors().values())

    # --- Teleop ---------------------------------------------------------------

    def enable_peg(self, timeout: float = 10.0) -> None:
        """Enable PEG's differential IK, as the RViz panel does before teleop.

        A mode transition and the action-chunk executor leave PEG disabled; a
        teleop client enables it. Raises RuntimeError when PEG refuses or its
        diagnostics do not report it active in ``timeout``.
        """
        from std_srvs.srv import SetBool  # noqa: PLC0415
        response = self.ros.call(SetBool, self.peg_enable_service,
                                 SetBool.Request(data=True), timeout)
        if not response.success:
            raise RuntimeError(f'PEG enable refused: {response.message}')
        start = time.monotonic()
        active = self.ros.wait_for(
            lambda: any(d.get('active') == 'true' for _, d in self.peg.diagnostics.since(start)),
            timeout)
        if not active:
            raise RuntimeError(f'PEG not active {timeout:.0f} s after enabling it')

    def select_mode(self, mode: str) -> None:
        """Switch the control mode, then enable PEG for teleop."""
        self.modes.switch(mode)
        self.enable_peg()

    def baseline_problems(self) -> List[str]:
        """What differs from the baseline a test may start from; empty when none."""
        problems = []
        if self.spawned:
            problems.append(f'spawned bodies left: {sorted(self.spawned)}')
        if self.moved:
            problems.append(f'moved bodies left: {self.moved}')
        position, orientation = self.driver.ee_pose()
        offset = float(np.linalg.norm(position - self.home[0]))
        if offset > HOME_TOLERANCE_M:
            problems.append(f'end effector {offset:.3f} m from home')
        joint_offset = self.joint_offset()
        if joint_offset > HOME_JOINT_TOLERANCE_RAD:
            problems.append(f'arm joints up to {joint_offset:.3f} rad from home')
        diagnostics = self.peg.latest() or {}
        if diagnostics.get('active') != 'true':
            problems.append(f"PEG not active ({diagnostics.get('_message', 'no diagnostics')})")
        cameras = {c: s for c, s in self.cameras_accepted().items() if s != 'ACCEPTED'}
        if cameras:
            problems.append(f'cameras not accepted: {cameras}')
        elif not self.calibration_consistent(scale=1.5):
            problems.append(f'calibration off the camera poses: {self.calibration_errors()}')
        return problems

    # --- Cleanup --------------------------------------------------------------

    def park(self, bodies: List[str]) -> None:
        """Move bodies out of the way, onto the floor; the cleanup puts them back."""
        parking = self.plans['sim']['parking']
        start, step = np.asarray(parking['start'], float), np.asarray(parking['step'], float)
        for index, body in enumerate(bodies):
            self.moved.append(body)
            self.sim.set_body_pose(body, start + index * step, (0.0, 0.0, 0.0, 1.0))

    def return_home(self, report: Optional[Dict[str, Any]] = None) -> None:
        """Bring the arm home: the end effector by teleop, then the joints if they are off.

        Teleop brings the end effector home, but it leaves the arm's null space where the
        motion took it, so the joints are checked again after it. An arm whose joints are
        far from home is reset first, so the teleop starts from home. A failed teleop
        leaves the joints to the reset; SessionDirty when the joints stay off.
        """
        report = {} if report is None else report
        if self.joint_offset() > HOME_JOINT_TOLERANCE_RAD:
            self._reset_home_joints(report)
            return
        try:
            self.drive_home()
        except (SessionDirty, RuntimeError, TimeoutError) as error:
            report['teleop home'] = str(error)
            self._reset_home_joints(report)
            return
        if self.joint_offset() > HOME_JOINT_TOLERANCE_RAD:
            report['joints after teleop'] = self.joint_offset()
            self._reset_home_joints(report)

    def _reset_home_joints(self, report: Dict[str, Any]) -> None:
        """Put the arm on its home joints and enable PEG; raise SessionDirty if it stays off.

        The end effector is then home too, so it is not driven there.
        """
        report['joints_restored_from_rad'] = self.joint_offset()
        left = self.restore_home_joints()
        report['joints_left_after_reset_rad'] = left
        if left > HOME_JOINT_TOLERANCE_RAD:
            raise SessionDirty(f'arm joints still {left:.3f} rad from home after the reset')
        self.enable_peg()

    def restore_home_joints(self) -> float:
        """Put the arm back on its home joints in the simulator; the offset left.

        Teleop cannot bring back the arm's null space, so an arm whose end
        effector is home may still sit on other joint angles. The arm controller
        keeps moving for a moment after the set, so the set is repeated until the
        joints hold within tolerance or the time runs out.
        """
        from std_srvs.srv import SetBool  # noqa: PLC0415
        self.driver.stop()
        # PEG holds the end effector and pulls the null space back toward its resting
        # posture, which moves the reset joints away again: it is off during the reset.
        self.ros.call(SetBool, self.peg_enable_service, SetBool.Request(data=False), 10.0)
        deadline = time.monotonic() + self.limits['reset']['settle_timeout_s']
        while True:
            self.sim.set_joints(self.plans['sim']['robot_body_id'], self.home_joints)
            time.sleep(self.limits['reset']['settle_s'])
            offset = self.joint_offset()
            if offset <= HOME_JOINT_TOLERANCE_RAD or time.monotonic() > deadline:
                break
        self.enable_peg()
        return offset

    def drive_home(self) -> None:
        """Teleop the end effector back to the session's home pose."""
        limits = self.limits['peg']
        self.enable_peg()
        run = self.driver.run(self.home[0], self.home[1], 'reach',
                              limits['reach_position_tolerance_m'] * 2,
                              limits['reach_orientation_tolerance_rad'] * 2)
        if run.reached_at is None:
            raise SessionDirty(f'home not reached: {run.final_error_m:.3f} m away')

    def remove_spawned(self) -> None:
        """Remove every body a test spawned."""
        for name, body_id in list(self.spawned.items()):
            self.sim.remove_body(body_id)
            del self.spawned[name]

    def restore_poses(self) -> List[str]:
        """Put moved bodies, and objects that moved, back to their session-start pose."""
        sample = self.sim.state()
        restored = []
        for body, pose in self.initial_poses.items():
            if body == self.plans['sim']['robot_body']:
                continue
            links = sample.links.get(body)
            if not links:
                continue
            current = next(iter(links.values()))
            moved = (np.linalg.norm(current[0] - pose[0]) > POSE_RESTORE_M
                     or angle_between(current[1], pose[1]) > 0.02)
            if moved or body in self.moved:
                self.sim.set_body_pose(body, pose[0], pose[1])
                restored.append(body)
        self.moved.clear()
        return restored

    def cleanup(self) -> Dict[str, Any]:
        """Return the stack to its baseline; raise SessionDirty when it cannot."""
        report: Dict[str, Any] = {}
        self.driver.stop()
        for step, action in (('coordinator cancel', self.coordinator.cancel),
                             ('vla stop', self._stop_vla)):
            try:
                action()
            except Exception as error:  # noqa: BLE001 (best effort, checked below)
                report[step] = str(error)
        self.modes.switch(DEFAULT_MODE)
        self.remove_spawned()
        cameras_moved = any(name in self.plans['cameras']['poles'] for name in self.moved)
        report['restored'] = self.restore_poses()
        self.return_home(report)
        # PEG keeps pulling the null space after the teleop ends: let the arm settle, then reset
        # it if it has drifted past the settle tolerance, so the baseline check is not on the edge.
        time.sleep(self.limits['reset']['settle_before_check_s'])
        drift = self.joint_offset()
        if drift > self.limits['reset']['drift_tolerance_rad']:
            report['drift after settling'] = drift
            self._reset_home_joints(report)
        # A test can also drift the calibration without moving a camera (an
        # occluded tag), so it gets the same time to come back.
        if cameras_moved or not self.calibration_consistent():
            report['calibration before recovery'] = self.calibration_errors()
            limit = self.limits['calibration']['reaccept_timeout_s']
            start = time.monotonic()
            if not self.ros.wait_for(self.calibration_consistent, limit, period=1.0):
                raise SessionDirty(f'cameras not re-calibrated: {self.calibration_errors()}')
            report['calibration recovered_s'] = time.monotonic() - start
        time.sleep(1.0)
        problems = self.baseline_problems()
        if problems:
            raise SessionDirty('; '.join(problems))
        return report

    def _stop_vla(self) -> None:
        if not self.has_vla:
            return
        status = self.vla.status()
        if status.get('state') not in (None, 'idle', 'loading', 'fault'):
            self.vla.stop()
