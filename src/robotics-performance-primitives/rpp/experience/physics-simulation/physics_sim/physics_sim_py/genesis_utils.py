# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import time
from typing import Iterable, TYPE_CHECKING

import genesis as gs
import numpy as np

if TYPE_CHECKING:
    from genesis.engine.entities.rigid_entity import RigidEntity


def init_genesis(timestep=0.01, use_gui=True, n_substeps=25) -> gs.Scene:
    print(f"Initializing Genesis with timestep: {timestep}/{n_substeps}={timestep/float(n_substeps)} and GUI: {use_gui}")

    gs.init(
        seed=0,
        precision="64",
        debug=False,
        eps=1e-12,
        logging_level=None,
        backend=gs.gs_backend.cpu,
        theme="dark",
        logger_verbose_time=False
    )

    scene = gs.Scene(
        show_viewer=use_gui,
        show_FPS=False,
        viewer_options=gs.options.ViewerOptions(
            res=(1280, 960),
            camera_pos=(3.5, 0.0, 2.5),
            camera_lookat=(0.0, 0.0, 0.5),
            camera_fov=40,
            # refresh_rate=30,
            # max_FPS=30,
        ),
        vis_options=gs.options.VisOptions(
            show_world_frame=True,
            world_frame_size=1.0,
            show_link_frame=False,
            show_cameras=False,
            plane_reflection=False,
            ambient_light=(0.1, 0.1, 0.1),
        ),
        sim_options=gs.options.SimOptions(
            dt=timestep,
            substeps=n_substeps,
        ),
        rigid_options=gs.options.RigidOptions(
            enable_self_collision=True,
        ),
        # renderer=gs.renderers.RayTracer(),
        renderer=gs.renderers.Rasterizer(),
    )
    return scene


def set_camera(scene: gs.Scene,
               pose: None | np.ndarray = None,
               pos: tuple[float, float, float] = (3.5, 0.0, 2.5),
               lookat: tuple[float, float, float] = (0.0, 0.0, 0.5)):
    if not scene.is_built:
        print(f"Scene is not built yet. Cannot set camera.")
        return
    scene.viewer.set_camera_pose(
        # pose=np.array(pose),
        pos=np.array(pos),
        lookat=np.array(lookat),
    )


def get_actuable_joint_indices(entity: 'RigidEntity') -> list[int]:
    indices = []
    for idx in range(entity.n_joints):
        if (entity.joints[idx].type != gs.JOINT_TYPE.FIXED and
            entity.joints[idx].type != gs.JOINT_TYPE.FREE):
            indices.append(idx)
    return indices


def get_actuable_joint_names(entity: 'RigidEntity') -> list[str]:
    names = []
    for idx in get_actuable_joint_indices(entity):
        names.append(get_joint_name(entity, idx))
    return names


def get_joint_names(entity: 'RigidEntity') -> list[str]:
    names = []
    for idx in range(entity.n_joints):
        names.append(get_joint_name(entity, idx))
    return names


def get_joint_name(entity: 'RigidEntity', joint_id: int) -> str:
    return entity.joints[joint_id].name


def get_link_names(entity: 'RigidEntity') -> list[str]:
    names = []
    for idx in range(entity.n_links):
        names.extend(get_link_name(entity, idx))
    return names


def get_link_name(entity: 'RigidEntity', link_id: int) -> str:
    return entity.links[link_id].name


def print_body_info(entity: 'RigidEntity') -> str:
    pass


def get_joint_angles(entity: 'RigidEntity', joint_indices: list[int]=None) -> list[float]:
    return entity.get_dofs_position(dofs_idx_local=joint_indices).tolist()


def set_joint_angles(entity: 'RigidEntity', joint_indices: list[int], values: list[float]):
    entity.set_dofs_position(position=values,
                             dofs_idx_local=joint_indices,
                             zero_velocity=True)


def get_base_frame(entity: 'RigidEntity') -> str:
    return entity.base_link.name


def send_joint_pos_command(entity: 'RigidEntity', joint_indices: list[int], cmd: list[float]):
    entity.control_dofs_position(
        position=cmd,
        dofs_idx_local=joint_indices,
    )


def send_joint_vel_command(entity: 'RigidEntity', joint_indices: list[int], cmd: list[float]):
    entity.control_dofs_velocity(
        velocity=cmd,
        dofs_idx_local=joint_indices,
    )


def send_joint_eff_command(entity: 'RigidEntity', joint_indices: list[int], cmd: list[float]):
    entity.control_dofs_force(
        force=cmd,
        dofs_idx_local=joint_indices,
    )


def main():
    scene = init_genesis()

    # when loading an entity, you can specify its pose in the morph.
    robot = scene.add_entity(
        gs.morphs.MJCF(
            file  = 'xml/franka_emika_panda/panda.xml',
            pos   = (1.0, 1.0, 0.0),
            euler = (0, 0, 0),
        ),
    )
    plane = scene.add_entity(
        gs.morphs.Plane(),
    )



    # Build the simulation
    scene.build()

    # Test the helper functions
    print(f"Actuable joint indices: {get_actuable_joint_indices(robot)}")
    j_indices = get_actuable_joint_indices(robot)
    dofs_idx = [i for i in range(len(j_indices))]
    print(f"Joints:")
    for idx, joint in enumerate(robot.joints):
        print(f"--| Id: {idx:02d} | Name: {joint.name} | Type: {joint.type}")
        if joint.type != gs.JOINT_TYPE.FIXED and joint.type != gs.JOINT_TYPE.FREE:
            print(f"----| Pos: {robot.get_dofs_position(dofs_idx_local=[j_indices.index(idx)])} | Vel: {robot.get_dofs_velocity(dofs_idx_local=[j_indices.index(idx)])} | Limits: {joint.dofs_limit}")
    print(f"Links:")
    for idx in range(robot.n_links):
        print(f"--| Link {idx:02d} name: {get_link_name(robot, idx)}")


    robot.set_dofs_kp(
        kp             = np.array([4500, 4500, 3500, 3500, 2000, 2000, 2000, 100, 100]),
        dofs_idx_local = dofs_idx,
    )
    # set velocity gains
    robot.set_dofs_kv(
        kv             = np.array([450, 450, 350, 350, 200, 200, 200, 10, 10]),
        dofs_idx_local = dofs_idx,
    )

    sim_time = 0
    for i in range(10000):
        scene.step()
        if i < 500:
            set_camera(scene, pos=(i*0.01, 0.0, 2.5), lookat=(0.0, 0.0, 0.0))

        send_joint_vel_command(robot, [2], [np.sin(sim_time * np.pi * 0.2) * 1.0])
        send_joint_pos_command(robot, [0,1,3,4,5,6,7,8], np.zeros(8).tolist())

        sim_time += scene.dt






if __name__ == "__main__":
    main()
