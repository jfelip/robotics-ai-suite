# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""PEG telemetry for the checks: diagnostics, constraint influences, output."""

from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

STATUS_SUFFIX = '/intel_peg'


def parse_diagnostics(message: Any) -> Optional[Dict[str, str]]:
    """Key-values of PEG's status in a DiagnosticArray, or None if it has none."""
    for status in message.status:
        if status.name.endswith(STATUS_SUFFIX):
            values = {item.key: item.value for item in status.values}
            values['_level'] = str(int.from_bytes(status.level, 'little')
                                   if isinstance(status.level, bytes) else status.level)
            values['_message'] = status.message
            return values
    return None


def number(values: Dict[str, str], key: str, default: float = float('nan')) -> float:
    """A diagnostics value as a float ('inf' and missing keys included)."""
    try:
        return float(values.get(key, default))
    except (TypeError, ValueError):
        return default


@dataclass(frozen=True)
class Influence:
    """The parts of one ConstraintInfluence the checks use."""

    constraint_type: str
    obstacle_name: str
    robot_link: str
    distance: float
    is_active: bool


def compact_influences(message: Any) -> List[Influence]:
    """Influences of a ConstraintInfluenceArray message."""
    return [Influence(i.constraint_type, i.obstacle_name, i.robot_link, float(i.distance),
                      bool(i.is_active)) for i in message.influences]


def engaged(samples: Iterable[Tuple[float, List[Influence]]], types: Sequence[str],
            obstacle: str = '') -> List[Influence]:
    """Active influences of the given types whose obstacle name contains ``obstacle``."""
    return [influence for _, influences in samples for influence in influences
            if influence.is_active and influence.constraint_type in types
            and obstacle in influence.obstacle_name]


# PEG's per-type minimum distances, keyed by the constraint type they belong to.
DISTANCE_KEYS = {'collision': 'min_env_distance', 'self_collision': 'min_self_distance',
                 'esdf': 'min_esdf_distance'}


def _finite_min(windows: Sequence[Dict[str, str]], key: str) -> float:
    values = [number(v, key) for v in windows if key in v]
    values = [d for d in values if np.isfinite(d)]
    return min(values) if values else float('inf')


def diagnostics_summary(samples: Iterable[Tuple[float, Dict[str, str]]]) -> Dict[str, Any]:
    """Worst values over a run of diagnostics messages."""
    windows = [values for _, values in samples]
    solve_p99 = [number(v, 'solve_ms_p99') for v in windows if 'solve_ms_p99' in v]
    solve_mean = [number(v, 'solve_ms_mean') for v in windows if 'solve_ms_mean' in v]
    output_hz = [number(v, 'output_freq_hz_mean') for v in windows
                 if 'output_freq_hz_mean' in v]
    min_distance = [number(v, 'min_collision_distance') for v in windows]
    min_distance = [d for d in min_distance if np.isfinite(d)]
    per_type = {key: _finite_min(windows, key) for key in DISTANCE_KEYS.values()}
    return {
        **per_type,
        'windows': len(windows),
        'solve_ms_p99_max': max(solve_p99) if solve_p99 else float('nan'),
        'solve_ms_mean_max': max(solve_mean) if solve_mean else float('nan'),
        'output_hz_min': min(output_hz) if output_hz else float('nan'),
        'min_collision_distance': min(min_distance) if min_distance else float('inf'),
        'inactive_windows': sum(1 for v in windows if v.get('active') == 'false'),
        'recovery_windows': sum(1 for v in windows if v.get('recovery_active') == 'true'),
        'primary_unconverged_windows': sum(1 for v in windows
                                           if v.get('primary_converged') == 'false'),
        'cbf_unconverged_windows': sum(1 for v in windows if v.get('cbf_converged') == 'false'),
        'clearance_violation_windows': sum(1 for v in windows
                                           if v.get('clearance_violation') == 'true'),
        'statistics_present': bool(solve_p99),
    }


def held_output(samples: Sequence[Tuple[float, np.ndarray]], end: float, window_s: float,
                deadband: float) -> Dict[str, float]:
    """Output std and sign reversals per joint over the last window before ``end``."""
    from harness.metrics import sign_changes  # noqa: PLC0415
    held = np.array([v for t, v in samples if end - window_s <= t < end])
    if held.size == 0:
        return {'samples': 0, 'std_max': float('nan'), 'sign_changes_max': 0}
    return {
        'samples': int(held.shape[0]),
        'std_max': float(held.std(axis=0).max()),
        'sign_changes_max': int(max(sign_changes(held[:, j], deadband)
                                    for j in range(held.shape[1]))),
    }


class PegMonitor:
    """Records PEG's diagnostics, influences and output commands."""

    def __init__(self, ros: Any, diagnostics_topic: str, influences_topic: str,
                 output_topic: str) -> None:
        from diagnostic_msgs.msg import DiagnosticArray  # noqa: PLC0415
        from policy_execution_guardrails_msgs.msg import ConstraintInfluenceArray  # noqa
        from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        from std_msgs.msg import Float64MultiArray  # noqa: PLC0415
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.diagnostics = ros.record(diagnostics_topic, DiagnosticArray, maxlen=5000,
                                      transform=parse_diagnostics, qos=reliable)
        self.influences = ros.record(influences_topic, ConstraintInfluenceArray,
                                     maxlen=5000, transform=compact_influences, qos=reliable)
        self.output = ros.record(output_topic, Float64MultiArray, maxlen=600000,
                                 transform=lambda m: np.asarray(m.data, dtype=float),
                                 qos=QoSProfile(depth=200,
                                                reliability=ReliabilityPolicy.RELIABLE))

    def summary(self, start: float, end: float) -> Dict[str, Any]:
        """Worst diagnostics values in [start, end)."""
        return diagnostics_summary((t, v) for t, v in self.diagnostics.since(start, end)
                                   if v is not None)

    def engaged(self, start: float, end: float, types: Sequence[str],
                obstacle: str = '') -> List[Influence]:
        """Active influences of the expected kind in [start, end)."""
        return engaged(self.influences.since(start, end), types, obstacle)

    def latest(self) -> Optional[Dict[str, str]]:
        """The newest diagnostics values."""
        return self.diagnostics.latest()
