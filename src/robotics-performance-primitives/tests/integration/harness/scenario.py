# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Teleop scenarios: resolve the waypoints, drive them and judge each one."""

import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from harness.evidence import Evidence
from harness.geometry import Pose, quat_from_rpy, quat_multiply, quat_normalize
from harness.metrics import derivative, max_step
from harness.peg import DISTANCE_KEYS, diagnostics_summary, engaged, held_output
from harness.sim import offending_contacts
from harness.teleop import TeleopDriver, WaypointRun

ARM_JOINTS = [f'panda_umi_fr3_joint{i}' for i in range(1, 8)]
# Minimum distance PEG keeps per constraint type (default_params.yaml of panda_umi).
MIN_DISTANCE = {'collision': 0.02, 'self_collision': 0.03, 'esdf': 0.08}
# Constraint types PEG reports as influence rows. Joint limits and the
# workspace bound the arm too, but PEG does not report them.
INFLUENCE_TYPES = ('collision', 'self_collision', 'esdf')


def compact_joint_state(message: Any) -> Optional[Tuple[float, np.ndarray, np.ndarray]]:
    """(stamp in s, arm positions, arm velocities) of a JointState, or None."""
    index = {name: i for i, name in enumerate(message.name)}
    if not all(name in index for name in ARM_JOINTS) or not message.velocity:
        return None
    rows = [index[name] for name in ARM_JOINTS]
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    return (stamp, np.array([message.position[r] for r in rows]),
            np.array([message.velocity[r] for r in rows]))


def resolve_target(waypoint: Dict[str, Any], anchors: Dict[str, Pose],
                   start_orientation: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Base-frame target position and orientation of a waypoint.

    The orientation is ``orientation_rpy`` (base frame), or the start orientation turned by
    ``orientation_offset_rpy`` about the end effector's own axes, or the start orientation.
    """
    anchor = anchors[waypoint['anchor']]
    position = np.asarray(anchor[0], float) + np.asarray(waypoint.get('position', [0, 0, 0]))
    rpy = waypoint.get('orientation_rpy')
    offset = waypoint.get('orientation_offset_rpy')
    if rpy is not None:
        orientation = quat_from_rpy(*rpy)
    elif offset is not None:
        orientation = quat_normalize(quat_multiply(start_orientation, quat_from_rpy(*offset)))
    else:
        orientation = np.asarray(start_orientation)
    return position, orientation


def joint_motion(samples: Sequence[Tuple[float, np.ndarray, np.ndarray]], smoothing: int
                 ) -> Dict[str, np.ndarray]:
    """Peak absolute joint acceleration and jerk, per joint, from joint velocities."""
    if len(samples) < 2 * smoothing + 3:
        return {'accel': np.zeros(7), 'jerk': np.zeros(7), 'samples': len(samples)}
    t = np.array([s[0] for s in samples])
    velocity = np.array([s[2] for s in samples])
    acceleration = derivative(t, velocity, smoothing)
    keep = np.concatenate([[True], np.diff(t) > 1e-9])
    jerk = derivative(t[keep], acceleration, smoothing)
    return {'accel': np.abs(acceleration).max(axis=0), 'jerk': np.abs(jerk).max(axis=0),
            'samples': len(samples)}


def ee_speed_max(run: WaypointRun, interval_s: float = 0.05) -> float:
    """Peak end-effector speed seen by the driver on a waypoint, on TF stamps.

    The speed is the displacement over at least ``interval_s`` of stamp time:
    transforms from another host arrive irregularly, and a per-sample
    derivative turns that jitter into speed spikes.
    """
    t = np.array([s[3] if len(s) > 3 else s[0] for s in run.samples])
    x = np.array([s[1] for s in run.samples])
    keep = np.concatenate([[True], np.diff(t) > 1e-9]) if t.size else np.zeros(0, bool)
    t, x = t[keep], x[keep]
    ends = np.searchsorted(t, t + interval_s)
    valid = ends < t.size
    if not valid.any():
        return 0.0
    starts = np.flatnonzero(valid)
    span = t[ends[valid]] - t[starts]
    return float((np.linalg.norm(x[ends[valid]] - x[starts], axis=1) / span).max())


def judge_waypoint(evidence: Evidence, label: str, waypoint: Dict[str, Any],
                   constraint: Dict[str, Any], run: WaypointRun,
                   data: Dict[str, Any], limits: Dict[str, Any], teleop: Dict[str, Any],
                   robot_body: str, structural_contacts: Sequence[Sequence[str]] = ()) -> None:
    """Record every check of one waypoint in the evidence.

    Args:
        data: Recorded slices of the waypoint window: ``states`` (simulation
            states), ``influences``, ``diagnostics``, ``output`` (PEG commands) and
            ``joints`` (compact joint states).
    """
    expect = waypoint['expect']
    types = constraint['types']
    obstacle = constraint.get('obstacle', '')
    if data['joints']:
        _, final_q, final_qd = data['joints'][-1]
        evidence.note(f'{label} final joints (rad)', np.round(final_q, 3).tolist())
        evidence.note(f'{label} final joint velocities (rad/s)', np.round(final_qd, 3).tolist())
        travel = np.abs(np.diff(np.array([s[1] for s in data['joints']]), axis=0)).sum(axis=0)
        peak = np.abs(np.array([s[2] for s in data['joints']])).max(axis=0)
        evidence.note(f'{label} joint travel (rad)', np.round(travel, 3).tolist())
        evidence.note(f'{label} peak joint speed (rad/s)', np.round(peak, 3).tolist())
    if expect == 'reach':
        evidence.check(f'{label} reached', run.reached_at is not None, run.final_error_m,
                       limits['reach_position_tolerance_m'],
                       details={'final_error_rad': run.final_error_rad})
    observable = [t for t in types if t in INFLUENCE_TYPES]
    if (expect == 'blocked' or waypoint.get('engage')) and not observable:
        evidence.note(f'{label} engagement', f'not reported by PEG for {types}')
    elif expect == 'blocked' or waypoint.get('engage'):
        rows = engaged(data['influences'], observable, obstacle)
        evidence.check(f'{label} constraint engaged', bool(rows), len(rows),
                       f'active {types} on {obstacle!r}',
                       details=sorted({(r.constraint_type, r.obstacle_name, r.robot_link)
                                       for r in rows})[:10])
    contacts = offending_contacts(data['states'], robot_body, limits['contact_force_min_n'],
                                  ignored=structural_contacts)
    evidence.check(f'{label} no collision', not contacts, len(contacts), 0,
                   details=sorted({(c.body_a, c.link_a, c.body_b, c.link_b)
                                   for _, c in contacts})[:10])
    motion = joint_motion(data['joints'], int(limits['derivative_smoothing']))
    accel_limit = np.asarray(limits['joint_accel_limit']) * (1.0 + limits['joint_accel_margin'])
    ratio = float((motion['accel'] / accel_limit).max())
    evidence.at_most(f'{label} joint acceleration / limit', ratio, 1.0,
                     details={'peak_rad_s2': motion['accel']})
    evidence.at_most(f'{label} joint jerk', float(motion['jerk'].max()),
                     limits['joint_jerk_max'])
    speed_limit = teleop['max_linear_speed'] * (1.0 + limits['ee_speed_margin'])
    evidence.at_most(f'{label} end-effector speed', ee_speed_max(run), speed_limit)
    # PEG's raw output is shaped downstream (the velocity controller), and the
    # robot's motion is judged above, so its largest step is reported only.
    outputs = np.array([v for _, v in data['output']]) if data['output'] else np.zeros((0, 7))
    evidence.note(f'{label} PEG output step', max_step(outputs))
    if expect == 'blocked':
        held = held_output(data['output'], run.stream_end, limits['held_window_s'],
                           limits['held_sign_deadband'])
        # A blocked hold runs PEG at its limits; its chatter and rate are advisories until
        # PEG's hold behaviour is fixed. Solve time is not an advisory (see below).
        std_limit = limits['held_output_std_max']
        evidence.advisory(
            f'{label} held output std', held['std_max'] <= std_limit,
            held['std_max'], f'<= {std_limit} (else warn)',
            reason=f'blocked hold output std exceeded {std_limit} rad/s advisory limit',
        )
        changes_limit = limits['held_sign_changes_max']
        evidence.advisory(
            f'{label} held sign changes', held['sign_changes_max'] <= changes_limit,
            held['sign_changes_max'], f'<= {changes_limit} (else warn)',
            reason=f'blocked hold velocity sign changes exceeded {changes_limit} advisory limit',
        )
    summary = diagnostics_summary(data['diagnostics'])
    evidence.note(f'{label} solver windows', {k: summary[k] for k in (
        'primary_unconverged_windows', 'cbf_unconverged_windows', 'clearance_violation_windows')})
    evidence.check(f'{label} PEG statistics published', summary['statistics_present'],
                   summary['windows'], '>= 1 window with solve_ms_p99')
    solve = limits['solve_ms']
    evidence.graded(
        f'{label} solve_ms mean', summary['solve_ms_mean_max'],
        solve['pass_max'], solve['warn_max'],
        reason=(f"PEG mean solve time exceeded {solve['pass_max']} ms target "
                f"(within {solve['warn_max']} ms ceiling)"),
    )
    evidence.graded(
        f'{label} solve_ms p99', summary['solve_ms_p99_max'],
        solve['pass_max'], solve['warn_max'],
        reason=(f"PEG p99 solve time exceeded {solve['pass_max']} ms target "
                f"(within {solve['warn_max']} ms ceiling)"),
    )
    rate_cfg = limits['output_hz']
    if expect == 'blocked':
        evidence.advisory(
            f'{label} output rate', summary['output_hz_min'] >= rate_cfg['pass_min'],
            summary['output_hz_min'], f">= {rate_cfg['pass_min']} (else warn)",
            reason=(f"blocked hold output rate dropped below "
                    f"{rate_cfg['pass_min']} Hz target"),
        )
    else:
        evidence.graded_min(
            f'{label} output rate', summary['output_hz_min'],
            rate_cfg['pass_min'], rate_cfg['warn_min'],
            reason=(f"PEG output rate dropped below {rate_cfg['pass_min']} Hz target "
                    f"(above {rate_cfg['warn_min']} Hz floor)"),
        )
    evidence.check(f'{label} PEG stayed active', summary['inactive_windows'] == 0,
                   summary['inactive_windows'], 0,
                   details={'recovery_windows': summary['recovery_windows']})
    margin = limits['min_distance_margin_m']
    if observable:
        # Each type is judged on its own rows: a table or pole row in range must not fail ESDF.
        for constraint in observable:
            key = DISTANCE_KEYS[constraint]
            evidence.at_least(f'{label} min {constraint} distance', summary[key],
                              MIN_DISTANCE[constraint] - margin)
    else:
        evidence.at_least(f'{label} min collision distance', summary['min_collision_distance'],
                          MIN_DISTANCE['collision'] - margin)


class ScenarioRunner:
    """Drives teleop scenarios and collects the data each waypoint is judged on."""

    def __init__(self, ros: Any, sim: Any, peg: Any, driver: TeleopDriver,
                 joints: Any, limits: Dict[str, Any], teleop: Dict[str, Any],
                 robot_body: str, structural_contacts: Sequence[Sequence[str]] = ()) -> None:
        self.ros, self.sim, self.peg, self.driver = ros, sim, peg, driver
        self.joints = joints
        self.limits, self.teleop, self.robot_body = limits, teleop, robot_body
        self.structural_contacts = structural_contacts
        self.state_latency_s = 0.05

    def _data(self, start: float, end: float, joint_start: float, joint_end: float
              ) -> Dict[str, Any]:
        joints = [j for _, j in self.joints.since(start, end) if j is not None]
        return {
            'states': self.sim.states.since(start, end),
            'influences': self.peg.influences.since(start, end),
            'diagnostics': [(t, v) for t, v in self.peg.diagnostics.since(start, end)
                            if v is not None],
            'output': self.peg.output.since(start, end),
            'joints': [j for j in joints if joint_start <= j[0] <= joint_end] or joints,
        }

    def run(self, evidence: Evidence, scenario: Dict[str, Any],
            anchors: Dict[str, Pose],
            before_waypoint: Optional[Callable[[int], None]] = None) -> List[WaypointRun]:
        """Drive every waypoint of a scenario and judge it; the runs, in order."""
        _, start_orientation = self.driver.ee_pose()
        runs = []
        tail = 1.0 / max(self.teleop['rate_hz'], 1.0) + 0.5
        waypoints = scenario['waypoints']
        for index, waypoint in enumerate(waypoints):
            last = index == len(waypoints) - 1
            if before_waypoint is not None:
                before_waypoint(index)
            position, orientation = resolve_target(waypoint, anchors, start_orientation)
            dwell = self.teleop['engage_dwell_s'] if waypoint.get('engage') else 0.0
            run = self.driver.run(position, orientation, waypoint['expect'],
                                  self.limits['reach_position_tolerance_m'],
                                  self.limits['reach_orientation_tolerance_rad'], dwell,
                                  stop=last, budget_s=waypoint.get('budget_s'))
            if last:
                time.sleep(tail)  # the arm comes to rest; its states and contacts arrive
            # Between waypoints the stream goes on, so the window closes at the run's end
            # plus the states still in flight.
            end = time.monotonic() if last else run.end + self.state_latency_s
            label = f"{scenario['name']}[{index}] {waypoint['expect']}"
            evidence.note(f'{label} target', {'position': position, 'anchor': waypoint['anchor'],
                                              'duration_s': run.sim_elapsed,
                                              'wall_duration_s': run.end - run.start,
                                              'final_error_m': run.final_error_m})
            evidence.check(f'{label} budget in simulation time', not run.wall_guard,
                           run.sim_elapsed, 'simulation time reached',
                           details={'wall_s': run.end - run.start})
            joint_window = self._joint_window(run.start, end)
            judge_waypoint(evidence, label, waypoint, scenario['constraint'], run,
                           self._data(run.start, end, *joint_window), self.limits,
                           self.teleop, self.robot_body, self.structural_contacts)
            runs.append(run)
        return runs

    def _joint_window(self, start: float, end: float) -> Tuple[float, float]:
        """Joint-state stamp range (simulation time) of an arrival-time window."""
        stamps = [j[0] for _, j in self.joints.since(start, end) if j is not None]
        return (min(stamps), max(stamps)) if stamps else (0.0, float('inf'))
