# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""Performance benchmark sanity check for MuJoCo 4 stepping rate."""

from pathlib import Path
import time

from physics_sim_mujoco.PhysicsSimulationMujoco import PhysicsSimulationMujoco

BOX_URDF = """<?xml version="1.0"?>
<robot name="bench_box">
  <link name="box">
    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
    </inertial>
    <collision>
      <geometry><box size="0.06 0.06 0.06"/></geometry>
    </collision>
  </link>
</robot>
"""


def test_stepping_rate_exceeds_realtime_budget(tmp_path: Path) -> None:
    """Multi-body MuJoCo stepping achieves >1000 steps/s in headless mode."""
    box_path = tmp_path / 'box.urdf'
    box_path.write_text(BOX_URDF, encoding='utf-8')
    sim = PhysicsSimulationMujoco(timestep=1.0 / 240.0, use_gui=False)
    try:
        sim.add_body('floor', '', fix_base=True)
        for i in range(6):
            sim.add_body(
                f'box_{i}', str(box_path), position=(0.12 * i, 0.0, 0.1 + 0.02 * i), fix_base=False
            )
        sim.build()

        n_steps = 1000
        start = time.perf_counter()
        for _ in range(n_steps):
            sim.step()
        elapsed = time.perf_counter() - start
        steps_per_sec = n_steps / max(elapsed, 1e-6)
        assert steps_per_sec > 1000.0, f'Expected >1000 steps/s, got {steps_per_sec:.1f}'
    finally:
        sim.disconnect()
