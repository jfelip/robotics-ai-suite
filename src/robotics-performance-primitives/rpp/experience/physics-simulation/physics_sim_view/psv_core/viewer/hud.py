# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Heads-up display text of the viewer: simulation clock, real-time factor and timestep."""

from dataclasses import dataclass, field
from typing import List, Optional


def format_sim_time(seconds: Optional[float]) -> str:
    """Format a simulation time as H:MM:SS.mmm, or '--' before the first state."""
    if seconds is None:
        return '--'
    millis = int(round(max(seconds, 0.0) * 1000.0))
    hours, rest = divmod(millis, 3600 * 1000)
    minutes, rest = divmod(rest, 60 * 1000)
    secs, millis = divmod(rest, 1000)
    return f'{hours}:{minutes:02d}:{secs:02d}.{millis:03d}'


@dataclass
class HudData:
    """What the display shows; fields stay None until their source has reported."""

    sim_time: Optional[float] = None
    engine: str = ''
    timestep: Optional[float] = None
    n_substeps: int = 1
    real_time_factor: Optional[float] = None
    step_rate: Optional[float] = None
    paused: bool = False
    viewer_fps: Optional[float] = None
    camera_rate: Optional[float] = None
    drag: Optional[str] = None
    overlays: List[str] = field(default_factory=list)
    cameras_without_tf: List[str] = field(default_factory=list)


def hud_lines(data: HudData) -> List[str]:
    """Lines of the display, top to bottom."""
    state = 'paused' if data.paused else 'running'
    lines = [f'Sim time  {format_sim_time(data.sim_time)}  ({state})']
    if data.real_time_factor is not None:
        lines.append(f'Real-time factor  {data.real_time_factor:.2f}x')
    if data.timestep is not None:
        substeps = f' x {data.n_substeps} substeps' if data.n_substeps > 1 else ''
        rate = f'  at {data.step_rate:.0f} Hz' if data.step_rate else ''
        engine = f'{data.engine}  ' if data.engine else ''
        lines.append(f'Physics  {engine}dt {data.timestep * 1000.0:.3f} ms{substeps}{rate}')
    rates = []
    if data.viewer_fps is not None:
        rates.append(f'viewer {data.viewer_fps:.0f} fps')
    if data.camera_rate is not None:
        rates.append(f'cameras {data.camera_rate:.0f} Hz')
    if rates:
        lines.append('Render  ' + ', '.join(rates))
    if data.overlays:
        lines.append('Showing  ' + ', '.join(data.overlays))
    if data.cameras_without_tf:
        lines.append('No TF for  ' + ', '.join(data.cameras_without_tf))
    lines.append(f'Dragging  {data.drag}' if data.drag else 'Ctrl+drag a body to push it')
    return lines
