#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

from collections import deque
import json
import zlib

import numpy as np
import time
from threading import Lock
import os

import rclpy
import rclpy.qos
import rclpy.time
import rclpy.duration

# Resolved RViz mesh paths, so each .obj file is checked and reported once.
_MESH_FILE_CACHE = {}
import tf_utils as tfu
from rclpy.node import Node as ROS2Node
import tf2_ros
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray
# from geometry_msgs.msg import PoseArray
# from std_msgs.msg import Float64
from std_msgs.msg import Float32
from std_msgs.msg import ColorRGBA
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Empty
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray
from geometry_msgs.msg import Point
from physics_sim.srv import AddBody
from physics_sim.srv import AttachBody
from physics_sim.srv import DetachBody
from physics_sim.srv import RemoveBody
from physics_sim.srv import SetBodyJoints
from physics_sim.srv import SetBodyPose
from physics_sim.srv import SetCamera

from physics_sim_interfaces.msg import SimulationState
from physics_sim_interfaces.msg import SimulationObject
from physics_sim_interfaces.msg import SimulationLink
from physics_sim_interfaces.msg import ContactInfo
from physics_sim_interfaces.msg import DragCommand
from physics_sim_interfaces.msg import SimulationStatus

from physics_sim_py.urdf_utils import (
    maybe_make_floating_urdf_with_report,
    get_root_link_from_xml as get_urdf_root_link,
    parse_fixed_joint_transforms,
    parse_holonomic_base_config as parse_holonomic_base_config_from_urdf,
)
from physics_sim_py.command_hold import CommandHoldPolicy, DEFAULT_COMMAND_TIMEOUT_S
from physics_sim_py.controllers import HolonomicWrenchConfig, HolonomicWrenchController
from physics_sim_py.drag_controller import DragController, DragParams


from physics_sim_py.GenericPhysicsSimulation import GenericSimulatedFTSensor
from physics_sim_py.provider_loader import load_provider_type, provider_names


def get_time_secs(node):
    return node.get_clock().now().nanoseconds / 1e9


class PhysicsSimulationROS(ROS2Node):
    def __init__(self):
        super().__init__('PhysicsSimulationROS')
        self.bodies = dict()  # {body_id : name}
        self.body_urdf_paths = dict()  # {body_id : urdf_path}
        self.cmd_subscribers = dict()  # {body_id : sub}
        self.base_cmd_subscribers = dict()  # {body_id : BaseCommandSubscriber}
        self.base_controllers = dict()  # {body_id : HolonomicWrenchController}
        self.base_controller_cfg = dict()  # {body_id : dict}
        self.state_publishers = dict()  # {body_id : pub}
        self.joint_state_publishers = dict()  # {body_id : pub}
        self.ft_sensor_publishers = dict()  # {body_id : {sensor_id: pub}}
        self.body_is_agent = dict()  # {body_id : bool}
        self.body_is_static = dict()  # {body_id : bool}
        self.body_frame_prefix = dict()  # {body_id : str}
        self.body_initial_joint_values = dict()  # {body_id : [positions]}
        self.body_hold_initial_pose = dict()  # {body_id : bool}
        self.attached_bodies = dict()  # {child body_id : parent body_id}
        self.marker_array_publisher = None  # TODO: Add marker array elements on states, jointstates, cmds and contacts
        self.sim_time = 0
        self.clock = Clock()
        self.mutex = Lock()
        self.dbg_markers = MarkerArray()
        self._dbg_markers_pending = False
        self.sim_engines = provider_names()
        self.is_saved = False
        self._logged_warnings = set()
        self._last_debug_markers_publish = 0.0
        self._debug_marker_prev_keys = set()

        # Declare and get ros parameters
        self.declare_parameter("name", "physics_sim_ros")
        self.declare_parameter("paused", False)
        self.declare_parameter("gui", True)
        self.declare_parameter("timestep", 0.004)
        self.declare_parameter("cmd_timeout", DEFAULT_COMMAND_TIMEOUT_S)
        self.declare_parameter("hold_on_timeout", True)
        self.declare_parameter("n_substeps", 1)
        # Publish rate of each body's pose and TF, in Hz. Lower rates leave more of each step
        # for the physics itself.
        self.declare_parameter("body_state_rate", 250.0)
        # Publish rate of the joint states, in Hz. It is measured in simulation time, so the rate
        # matches the physics step when it is at or above the step rate.
        self.declare_parameter("joint_state_rate", 250.0)
        # Publish rate of the simulation state, in Hz. The renderer places the arm links from it,
        # so it should be at least the render rate.
        self.declare_parameter("simulation_state_rate", 60.0)
        # ROS callbacks processed per physics step.
        self.declare_parameter("spin_calls_per_step", 3)
        # Most lag behind wall time the loop repays, in seconds of simulation. A longer stall
        # re-anchors the clock to wall time and is logged.
        self.declare_parameter("max_catch_up", 0.05)
        # Most physics steps one loop iteration takes, so the clock advances in small jumps:
        # ros2_control controllers on simulation time trip on a long update period (the FR3
        # velocity shaping above 20 ms). A lag is repaid over several iterations.
        self.declare_parameter("max_steps_per_loop", 2)
        self.declare_parameter("physics_engine", "pybullet")
        # Viewer drags: a spring pulls the grabbed point of a link toward the cursor target.
        self.declare_parameter("drag_stiffness", DragParams.stiffness)
        self.declare_parameter("drag_max_accel", DragParams.max_accel)
        self.declare_parameter("drag_timeout", DragParams.timeout)
        self.declare_parameter("drag_gravity_compensation", DragParams.gravity_compensation)
        self.declare_parameter("status_rate", 2.0)
        self.ns = self.get_parameter('name').get_parameter_value().string_value
        self.timestep = self.get_parameter('timestep').get_parameter_value().double_value
        self.cmd_timeout = self.get_parameter('cmd_timeout').get_parameter_value().double_value
        self.hold_on_timeout = self.get_parameter(
            'hold_on_timeout').get_parameter_value().bool_value
        self.command_hold = CommandHoldPolicy(hold_on_timeout=self.hold_on_timeout)
        self.use_gui = self.get_parameter('gui').get_parameter_value().bool_value
        self.is_paused = self.get_parameter('paused').get_parameter_value().bool_value
        self.use_sim_time = self.get_parameter('use_sim_time').get_parameter_value().bool_value
        self.n_substeps = self.get_parameter('n_substeps').get_parameter_value().integer_value
        self.body_state_rate = self.get_parameter('body_state_rate').get_parameter_value().double_value
        self.joint_state_rate = self.get_parameter('joint_state_rate').get_parameter_value().double_value
        self.simulation_state_rate = self.get_parameter('simulation_state_rate').get_parameter_value().double_value
        self.spin_calls_per_step = self.get_parameter(
            'spin_calls_per_step').get_parameter_value().integer_value
        self.max_catch_up = self.get_parameter('max_catch_up').get_parameter_value().double_value
        if self.max_catch_up < self.timestep:
            raise ValueError('max_catch_up must be at least one timestep')
        self._max_catch_up_steps = int(self.max_catch_up / self.timestep)
        self.max_steps_per_loop = self.get_parameter(
            'max_steps_per_loop').get_parameter_value().integer_value
        if self.max_steps_per_loop < 1:
            raise ValueError('max_steps_per_loop must be at least one')
        if not self.body_state_rate > 0.0:
            raise ValueError('body_state_rate must be greater than zero')
        if self.spin_calls_per_step < 1:
            raise ValueError('spin_calls_per_step must be at least one')
        self.sim_engine = self.get_parameter('physics_engine').get_parameter_value().string_value
        self.drag = DragController(DragParams(
            stiffness=self.get_parameter('drag_stiffness').value,
            max_accel=self.get_parameter('drag_max_accel').value,
            timeout=self.get_parameter('drag_timeout').value,
            gravity_compensation=self.get_parameter('drag_gravity_compensation').value,
        ))
        self._drag_mass = 0.0
        self._status_period = 1.0 / max(float(self.get_parameter('status_rate').value), 0.1)
        self._last_status_publish = 0.0
        self._rt_window_seconds = 10.0
        self._rt_history = deque()

        if self.sim_engine not in self.sim_engines:
            raise ValueError(
                f"Requested physics provider '{self.sim_engine}' is not installed. "
                f"Available providers: {self.sim_engines}"
            )
        engine_type = load_provider_type(self.sim_engine)
        self.sim = engine_type(self.timestep, self.use_gui, self.n_substeps)

        # Subscribe, advertise and configure services
        self.pub_time = None
        if not self.sim.owns_sim_clock:
            self.pub_time = self.create_publisher(
                Clock,
                self.ns + "/sim_time",
                qos_profile=rclpy.qos.qos_profile_system_default,
            )
        self.pub_dbg_markers = self.create_publisher(MarkerArray, self.ns + "/debug_markers",
                                                     qos_profile=rclpy.qos.qos_profile_system_default)
        
        self.pub_sim_state = self.create_publisher(SimulationState, self.ns + "/simulation_state",
                                                   qos_profile=rclpy.qos.qos_profile_system_default)
        self.pub_sim_status = self.create_publisher(
            SimulationStatus, self.ns + "/simulation_status",
            qos_profile=rclpy.qos.qos_profile_system_default)
        # Depth 1: only the latest drag target matters, and a release must not queue behind it.
        self.sub_drag = self.create_subscription(
            DragCommand, self.ns + "/drag_command", self._on_drag_command,
            rclpy.qos.QoSProfile(depth=1, reliability=rclpy.qos.ReliabilityPolicy.RELIABLE))

        self.srv_pause = self.create_service(Empty, self.ns + '/pause', self._srv_pause)
        self.srv_unpause = self.create_service(Empty, self.ns + '/unpause', self._srv_resume)
        self.srv_set_model_joints = self.create_service(SetBodyJoints,
                                                        self.ns + '/set_body_joints',
                                                        self._srv_set_model_joints)
        self.srv_set_body_pose = self.create_service(SetBodyPose,
                                 self.ns + '/set_body_pose',
                                 self._srv_set_body_pose)
        self.srv_add_body = self.create_service(AddBody, self.ns + '/add_body', self._srv_add_body)
        self.srv_del_body = self.create_service(RemoveBody, self.ns + '/remove_body', self._srv_del_body)
        self.srv_attach_body = self.create_service(AttachBody, self.ns + '/attach_body', self._srv_attach_body)
        self.srv_detach_body = self.create_service(DetachBody, self.ns + '/detach_body', self._srv_detach_body)
        self.srv_set_camera = self.create_service(SetCamera, self.ns + '/set_camera', self._srv_set_camera)
        self.srv_build = self.create_service(Trigger, self.ns + '/build', self._srv_build_simulation)
        self.srv_reset = self.create_service(Empty, self.ns + '/reset', self._srv_reset)

        # For backends that require build-before-step (e.g. MuJoCo, Genesis),
        # auto-pause the simulation until build() is called via the build service.
        # After build, auto-unpause UNLESS the user explicitly requested paused start.
        self._user_requested_paused = self.is_paused
        self._auto_paused_for_build = False
        if self.sim.requires_build and not self.is_paused:
            self.get_logger().info(
                f"Auto-pausing '{self.sim_engine}' backend until build() is called. "
                f"The BodySpawner will trigger build after loading all bodies."
            )
            self.is_paused = True
            self._auto_paused_for_build = True

    def add_body(self, name, urdf, position=(0, 0, 0), orientation=(0, 0, 0, 1),
                 static=False, agent=False, joint_groups=None, joint_values=None,
                 options=None, sensors=None, frame_prefix=""):
        """
        Add a body to the simulation.
        
        Args:
            name: Unique name for this body instance
            urdf: Path to the URDF file
            position: Initial position (x, y, z)
            orientation: Initial orientation quaternion (x, y, z, w)
            static: If True, body is fixed in place
            agent: If True, body is a controlled agent with joint publishers
            joint_groups: Dict mapping group names to joint indices
            joint_values: Initial joint values
            options: Additional backend-specific options
            sensors: List of sensor configurations
            frame_prefix: Prefix for TF frames (e.g., 'r1_' for multi-robot support).
                         When set, all published TF frames will be prefixed with this string,
                         allowing multiple instances of the same robot to coexist.
        """
        # Backend-agnostic URDF preprocessing: when a floating base is requested (static/fixed_base=False),
        # strip a dummy 'world' link fixed to the model root (common in Bullet-style URDFs).
        urdf_to_load = urdf
        original_urdf = urdf  # Keep original for collision cache lookup
        if not static:
            urdf_to_load, warning = maybe_make_floating_urdf_with_report(urdf)
            if warning:
                self.get_logger().warn(warning)

        # Optional: configure holonomic base control from URDF tags (no YAML required).
        base_cfg = parse_holonomic_base_config_from_urdf(urdf_to_load)

        # Pass original_urdf_path so collision cache matches launch file's cache
        body_id = self.sim.add_body(name, urdf_to_load, position, orientation, static, agent, options, sensors,
                                    original_urdf_path=original_urdf)

        mesh_path, coll_path = self.sim.get_body_marker_resources(body_id)

        self.bodies[body_id] = name
        self.body_urdf_paths[body_id] = urdf_to_load  # Store the URDF path for collision geometry extraction
        self.body_is_agent[body_id] = bool(agent)
        self.body_is_static[body_id] = bool(static)
        self.body_frame_prefix[body_id] = frame_prefix
        if joint_values is not None:
            self.body_initial_joint_values[body_id] = [float(value) for value in joint_values]
        self.body_hold_initial_pose[body_id] = bool(
            (options or {}).get("hold_initial_pose", False)
        )

        if base_cfg and base_cfg.get('type') == 'holonomic_wrench':
            self.base_controller_cfg[body_id] = base_cfg
            self.base_cmd_subscribers[body_id] = PhysicsSimulationROS.BaseCommandSubscriber(
                self,
                self.ns + "/" + name + "/base",
                body_id,
                cmd_timeout=self.cmd_timeout,
            )

            cfg_kwargs = dict(base_cfg)
            cfg_kwargs.pop('type', None)
            try:
                cfg = HolonomicWrenchConfig(**cfg_kwargs)
            except TypeError as e:
                self.get_logger().warn(
                    f"Invalid holonomic base controller parameters in URDF for '{name}': {e}. Using defaults."
                )
                cfg = HolonomicWrenchConfig()
            self.base_controllers[body_id] = HolonomicWrenchController(cfg)

        # Use the original URDF so TF names match robot_state_publisher and
        # retain fixed links removed by backend preprocessing.
        base_link = get_urdf_root_link(original_urdf)
        if not base_link:
            base_link = self.sim.get_body_base_frame(body_id)
        if agent:
            self.get_logger().info(f"Added agent {name} with base link {base_link} (from original URDF, frame_prefix='{frame_prefix}')")

        self.state_publishers[body_id] = PhysicsSimulationROS.StatePublisher(
            self,
            self.ns + "/" + name + "/link_states",
            body_id,
            name,
            mesh_path=mesh_path,
            coll_path=coll_path,
            is_actor=agent,
            base_link=base_link,
            rate=self.body_state_rate,
            frame_prefix=frame_prefix,
            urdf_path=original_urdf,
            publish_root_tf=bool((options or {}).get('publish_root_tf', True)),
        )

        if agent:
            if joint_values is not None:
                assert len(self.sim.body_joint_names[body_id]) == len(joint_values), \
                    (f"Number of initial joint values ({len(joint_values)}) and "
                     f"number of body joints {len(self.sim.body_joint_names[body_id])} do not match. "
                     f"Initial joint values must set all joints.")

                self.sim.set_body_joints(body_id, range(len(self.sim.body_joint_names[body_id])), joint_values)

            self.joint_state_publishers[body_id] = PhysicsSimulationROS.JointStatePublisher(
                self,
                self.ns + "/" + name,
                body_id,
                rate=self.joint_state_rate,
                joint_groups=joint_groups
            )

            self.get_logger().info(f"Creating controllers for agent: {name}")
            body_joint_names = self.sim.body_joint_names.get(body_id, [])
            body_mimic_map = self.sim.body_joint_mimic_map.get(body_id, {})
            if joint_groups is None:
                joint_cmd_sub = PhysicsSimulationROS.JointsCommandSubscriber(
                    self,
                    self.ns + "/" + name,
                    body_id,
                    joint_indices=range(len(self.sim.body_joint_names[body_id])),
                    cmd_timeout=self.cmd_timeout,
                    joint_names=body_joint_names,
                    mimic_map=body_mimic_map,
                )
                self.cmd_subscribers[body_id] = [joint_cmd_sub]
            else:
                self.cmd_subscribers[body_id] = list()
                for group_name, joint_indices in joint_groups.items():
                    joint_idx_to_group_idx = {joint_idx: group_idx for group_idx, joint_idx in enumerate(joint_indices)}
                    group_joint_names = [body_joint_names[idx] for idx in joint_indices]
                    group_mimic_map = {}
                    for follower_idx, mimic_info in body_mimic_map.items():
                        parent_idx = mimic_info["parent_idx"]
                        if follower_idx not in joint_idx_to_group_idx or parent_idx not in joint_idx_to_group_idx:
                            continue
                        group_mimic_map[joint_idx_to_group_idx[follower_idx]] = {
                            "parent_idx": joint_idx_to_group_idx[parent_idx],
                            "multiplier": mimic_info["multiplier"],
                            "offset": mimic_info["offset"],
                        }
                    joint_cmd_sub = PhysicsSimulationROS.JointsCommandSubscriber(
                        self,
                        self.ns + "/" + name + "/" + group_name,
                        body_id,
                        joint_indices=joint_indices,
                        cmd_timeout=self.cmd_timeout,
                        joint_names=group_joint_names,
                        mimic_map=group_mimic_map,
                    )

                    self.get_logger().info(
                        f"Creating controllers for joint group [{group_name}] with joint indices: {joint_indices}")

                    self.cmd_subscribers[body_id].append(joint_cmd_sub)

        # Attach any sensor that was added to the body
        if body_id in self.sim.body_ft_sensors.keys():
            self.ft_sensor_publishers[body_id] = dict()
            # A sensor may set an absolute "topic" to publish under the name a real
            # robot uses instead of the simulator namespace.
            custom_topics = {s.get("name"): s["topic"] for s in (sensors or []) if s.get("topic")}
            for sensor_id in self.sim.body_ft_sensors[body_id].keys():
                self.ft_sensor_publishers[body_id][sensor_id] = \
                    PhysicsSimulationROS.ForceSensorPublisher(
                        self,
                        custom_topics.get(sensor_id, f"{self.ns}/{name}/{sensor_id}/wrench"),
                        sensor=self.sim.body_ft_sensors[body_id][sensor_id],
                        frame_prefix=frame_prefix)


        return body_id

    def remove_body(self, body_id):
        self.sim.remove_body(body_id)
        self.attached_bodies = {child: parent for child, parent in self.attached_bodies.items()
                                if body_id not in (child, parent)}
        if body_id in self.bodies:
            del self.bodies[body_id]
        if body_id in self.body_urdf_paths:
            del self.body_urdf_paths[body_id]
        if body_id in self.state_publishers:
            del self.state_publishers[body_id]
        if body_id in self.cmd_subscribers:
            del self.cmd_subscribers[body_id]
        if body_id in self.joint_state_publishers:
            del self.joint_state_publishers[body_id]
        if body_id in self.ft_sensor_publishers:
            del self.ft_sensor_publishers[body_id]
        if body_id in self.body_is_agent:
            del self.body_is_agent[body_id]
        if body_id in self.body_is_static:
            del self.body_is_static[body_id]
        if body_id in self.body_frame_prefix:
            del self.body_frame_prefix[body_id]
        self.body_initial_joint_values.pop(body_id, None)
        self.body_hold_initial_pose.pop(body_id, None)
        self.command_hold.clear_body(body_id)

    def pause(self):
        self.is_paused = True
        # The real-time factor window restarts at resume, without the paused wall time.
        self._rt_history.clear()
        self.drag.release()

    def unpause(self):
        # Copy the state of the current simulation to
        # restore it when reset is called
        self.sim.save_state()
        self.is_saved = True
        self.is_paused = False

    def _seed_hold_targets_from_restored_state(self):
        for body_id, hold_initial in self.body_hold_initial_pose.items():
            if not hold_initial:
                continue
            joint_names = self.sim.body_joint_names.get(body_id)
            if not joint_names:
                self.body_initial_joint_values.pop(body_id, None)
                continue
            indices = list(range(len(joint_names)))
            restored = self.sim.get_body_joints(body_id, indices)
            if restored is not None and len(restored) == len(indices):
                self.body_initial_joint_values[body_id] = [float(value) for value in restored]
            else:
                self.body_initial_joint_values.pop(body_id, None)

    def reset(self):
        # The saved state predates any attachment, so drop them before restoring.
        for child_id in list(self.attached_bodies):
            self.sim.detach_body(child_id)
        self.attached_bodies.clear()
        self.command_hold.clear_all()
        for sub in self.cmd_subscribers.values():
            subs = sub if isinstance(sub, list) else [sub]
            for sub_i in subs:
                sub_i.reset()
        if self.is_saved:
            self.sim.load_state()
            self._seed_hold_targets_from_restored_state()
        else:
            self.get_logger().warn(
                "reset() called but no saved state exists. "
                "State is saved automatically after a successful /build call."
            )

    def step(self):
        self.sim.step()
        provider_clock = self.sim.get_sim_clock()
        if provider_clock is not None:
            self.clock.clock = provider_clock
            self.sim_time = float(provider_clock.sec) + float(provider_clock.nanosec) / 1e9
        else:
            self.sim_time += self.timestep
            self.clock.clock = rclpy.time.Time(seconds=self.sim_time, nanoseconds=0).to_msg()

    def _steps_behind(self, wall_start, sim_start):
        """Whole physics steps by which the simulation trails wall time since the anchor."""
        lag = (time.time() - wall_start) - (self.sim_time - sim_start)
        return max(0, int(round(lag / self.timestep)))

    @staticmethod
    def _steps_this_loop(lag_steps, max_steps_per_loop):
        """Physics steps of one loop iteration: one, or more to repay a lag, up to the bound."""
        return max(1, min(lag_steps, max_steps_per_loop))

    def run(self):
        t_print = time.time()
        t_start_unpaused = False
        t_wall_unpaused_start = None
        t_sim_unpaused_start = 0.0
        
        # Timing statistics for telemetry (use deque for O(1) rotation)
        self._timing_window = 50  # Rolling window for stats
        self._timing_history = {
            'loop': deque(maxlen=self._timing_window),
            'step': deque(maxlen=self._timing_window),
            'joint_cmds': deque(maxlen=self._timing_window),
            'update_states': deque(maxlen=self._timing_window),
            'publish': deque(maxlen=self._timing_window),
            'spin': deque(maxlen=self._timing_window),
        }
        self._loop_count = 0
        
        # Get backend info once
        backend_name = self.sim.__class__.__name__
        
        while self.context.ok():
            t_ini = time.time()
            # Process pending messages - reduced from 10 to 3 iterations
            spin_times = []
            for i in range(self.spin_calls_per_step):
                t_spin_i = time.time()
                rclpy.spin_once(node=self, timeout_sec=0)
                spin_times.append(time.time() - t_spin_i)
            t_spin = time.time() - t_ini
            self._publish_status()
            
            if self.is_paused:
                # The clock is anchored again at resume, so the pause is not repaid.
                t_start_unpaused = False
            else:
                if not t_start_unpaused:
                    t_start_unpaused = True
                    t_wall_unpaused_start = time.time()
                    t_sim_unpaused_start = self.sim_time

                # Mutex to prevent services from being called while the simulation is running
                self.mutex.acquire()
                tic = time.time()
                self._apply_joint_commands()
                self._apply_base_commands()
                self._apply_drag()
                t_joint_cmds = time.time() - tic
                tic = time.time()
                lag_steps = self._steps_behind(t_wall_unpaused_start, t_sim_unpaused_start)
                if lag_steps > self._max_catch_up_steps:
                    self.get_logger().warn(
                        f"Physics fell {lag_steps * self.timestep:.3f} s behind wall time; "
                        f"re-anchoring the clock (max_catch_up {self.max_catch_up:.3f} s)")
                    t_wall_unpaused_start = time.time()
                    t_sim_unpaused_start = self.sim_time
                    lag_steps = 0
                for _ in range(self._steps_this_loop(lag_steps, self.max_steps_per_loop)):
                    self.step()
                t_step = time.time() - tic
                tic = time.time()
                self.sim.update_body_states()
                t_update_states = time.time() - tic
                self._update_debug_markers()
                tic = time.time()
                self.publish()
                t_publish = time.time() - tic
                self.mutex.release()
                
                t_loop = time.time() - t_ini
                self._loop_count += 1
                rt_sample_time = time.time()
                self._rt_history.append((rt_sample_time, self.sim_time))
                rt_cutoff = rt_sample_time - self._rt_window_seconds
                while self._rt_history and self._rt_history[0][0] < rt_cutoff:
                    self._rt_history.popleft()
                
                # Update timing history
                for key, val in [('loop', t_loop), ('step', t_step), ('joint_cmds', t_joint_cmds),
                                 ('update_states', t_update_states), ('publish', t_publish), ('spin', t_spin)]:
                    self._timing_history[key].append(val * 1000)  # Store in ms

                # Print telemetry every second
                elapsed_wall_time = time.time() - t_wall_unpaused_start
                if time.time() - t_print >= 1.0:
                    t_print = time.time()
                    self._print_telemetry(
                        backend_name,
                        elapsed_wall_time,
                        t_loop,
                    )

            # Sleep to track real time
            t_loop = time.time() - t_ini
            if t_start_unpaused and self.timestep > t_loop:
                wall_elapsed = time.time() - t_wall_unpaused_start
                simulated_elapsed = self.sim_time - t_sim_unpaused_start
                simulation_lead = simulated_elapsed - wall_elapsed
                if simulation_lead > 0.0:
                    time.sleep(min(self.timestep - t_loop, simulation_lead))
    
    def _print_telemetry(self, backend_name, elapsed_wall_time, last_loop_time):
        """Print compact multi-line telemetry."""
        import numpy as np
        
        def stats(data):
            if not data:
                return 0, 0, 0
            return np.mean(data), np.std(data), np.max(data)
        
        loop_hz = 1000.0 / stats(self._timing_history['loop'])[0] if self._timing_history['loop'] else 0
        if len(self._rt_history) >= 2:
            rt_wall_elapsed = self._rt_history[-1][0] - self._rt_history[0][0]
            rt_sim_elapsed = self._rt_history[-1][1] - self._rt_history[0][1]
            rt_factor = rt_sim_elapsed / rt_wall_elapsed if rt_wall_elapsed > 0 else 0
        else:
            rt_factor = 0
        
        # Timing stats - format as 3x2 grid with aligned columns
        timing_keys = ['loop', 'step', 'joint_cmds', 'update_states', 'publish', 'spin']
        timing_items = []
        for key in timing_keys:
            mean, std, _ = stats(self._timing_history[key])
            label = key.replace('_', ' ').title()
            timing_items.append((label, f"{mean:5.1f}±{std:4.1f}ms"))
        
        # Pad to multiple of 3
        while len(timing_items) % 3 != 0:
            timing_items.append(("", ""))
        
        timing_lines = []
        for i in range(0, len(timing_items), 3):
            row_parts = [f"{item[0]:<14} {item[1]:>12}" for item in timing_items[i:i+3]]
            timing_lines.append("    " + "  ".join(row_parts))
        
        # Command modes - format as grid with longer mode names
        modes = []
        for body_id, sub in self.cmd_subscribers.items():
            body_name = self.bodies.get(body_id, f"b{body_id}")
            if isinstance(sub, list):
                for s in sub:
                    group = s.namespace.split('/')[-1] if hasattr(s, 'namespace') else '?'
                    mode_short = s.active_cmd_type.replace('joint_', '')  # pos/vel/eff
                    modes.append(f"{group}:{mode_short}")
            else:
                mode_short = sub.active_cmd_type.replace('joint_', '')
                modes.append(f"{body_name}:{mode_short}")
        
        # Pad modes to multiple of 3
        while len(modes) % 3 != 0:
            modes.append("")
        
        mode_lines = []
        for i in range(0, len(modes), 3):
            row = "    " + "  ".join(f"{item:<16}" for item in modes[i:i+3])
            mode_lines.append(row)
        
        # Bodies - format as grid
        bodies_items = [f"{name}({len(self.sim.body_joint_names.get(bid, []))}j)" 
                        for bid, name in self.bodies.items()]
        
        # Pad bodies to multiple of 3
        while len(bodies_items) % 3 != 0:
            bodies_items.append("")
        
        body_lines = []
        for i in range(0, len(bodies_items), 3):
            row = "    " + "  ".join(f"{item:<20}" for item in bodies_items[i:i+3])
            body_lines.append(row)
        
        header = f"Physics Engine: {backend_name}"
        header_line = f"  [ {header} ]"
        border = "  " + "-" * (len(header) + 6)
        
        lines = [
            "",
            border,
            header_line,
            border,
            f"  Status: t={self.sim_time:.1f}s, wall={elapsed_wall_time:.1f}s, "
            f"RT({self._rt_window_seconds:.0f}s)={rt_factor:.2f}x @ {loop_hz:.0f}Hz",
            "  Timing:",
        ] + timing_lines + [
            "  Bodies:",
        ] + body_lines + [
            "  Modes:",
        ] + mode_lines
        
        self.get_logger().info("\n".join(lines))

    def publish(self):
        if self.use_sim_time and self.pub_time is not None:
            self.pub_time.publish(self.clock)
        if self._dbg_markers_pending:
            self.pub_dbg_markers.publish(self.dbg_markers)
            self._dbg_markers_pending = False
        
        # Publish SimulationState and update PyrenderManager
        self._publish_simulation_state()

        for (body_id, pub) in self.state_publishers.items():
            state = self.sim.body_states.get(body_id)
            if state is None:
                continue
            pub.publish(state)
        for (body_id, pub) in self.joint_state_publishers.items():
            jstate = self.sim.body_joint_states.get(body_id)
            if jstate is None:
                continue
            pub.publish(jstate)

        for (body_id, ft_sensors) in self.ft_sensor_publishers.items():
            for ft_sensor_id in ft_sensors.keys():
                self.ft_sensor_publishers[body_id][ft_sensor_id].publish()

    def _apply_joint_subscriber_command(self, body_id, group_key, sub):
        cmd = sub.get_cmd()
        joint_indices = list(sub.get_joint_indices())
        if cmd is None:
            initial_positions = self.body_initial_joint_values.get(body_id)
            hold_initial = self.body_hold_initial_pose.get(body_id, False)
            provider_idle_cmd = self.sim.get_idle_joint_command(
                body_id,
                joint_indices,
                initial_positions if hold_initial else None,
            )
            hold_command = self.command_hold.resolve_idle_command(
                body_id,
                group_key,
                has_received_cmd=sub.has_received_cmd,
                hold_initial_pose=hold_initial,
                joint_indices=joint_indices,
                initial_positions=initial_positions,
                read_current_positions=lambda: self.sim.get_body_joints(body_id, joint_indices),
                provider_idle_cmd=provider_idle_cmd,
            )
            if hold_command is not None:
                self.sim.set_body_joints_control_command(
                    body_id, joint_indices, hold_command, 'joint_pos'
                )
            return
        self.command_hold.on_active_command(body_id, group_key)
        self.sim.set_body_joints_control_command(
            body_id, joint_indices=joint_indices, cmd=cmd, cmd_type=sub.get_cmd_type()
        )

    def _apply_joint_commands(self):
        for (body_id, sub) in self.cmd_subscribers.items():
            if isinstance(sub, PhysicsSimulationROS.JointsCommandSubscriber):
                self._apply_joint_subscriber_command(body_id, sub.namespace, sub)
            elif isinstance(sub, list):
                for sub_i in sub:
                    self._apply_joint_subscriber_command(body_id, sub_i.namespace, sub_i)

    def _apply_base_commands(self):
        for body_id, sub in self.base_cmd_subscribers.items():
            ctrl = self.base_controllers.get(body_id)
            if ctrl is None:
                continue

            cmd = sub.get_cmd()
            if cmd is None:
                continue

            name = self.bodies.get(body_id, str(body_id))
            try:
                pos_w, quat_xyzw = self.sim.get_body_base_pose(body_id)
                lin_w, ang_w = self.sim.get_body_base_velocity(body_id)
                mass = None
                try:
                    mass = self.sim.get_body_mass(body_id)
                except Exception:
                    mass = None

                if mass is None:
                    cfg_dict = self.base_controller_cfg.get(body_id, {})
                    if 'mass_kg' in cfg_dict:
                        mass = float(cfg_dict.get('mass_kg'))
                if mass is None:
                    raise RuntimeError("mass unknown (set mass_kg in URDF or implement backend mass query)")

                force_w, torque_w = ctrl.compute_wrench_world(
                    desired_twist=np.array([cmd[0], cmd[1], cmd[2]], dtype=float),
                    base_pose_xyzw=(pos_w, quat_xyzw),
                    base_vel_world=(lin_w, ang_w),
                    mass_kg=float(mass),
                )
                self.sim.apply_body_base_wrench_world(body_id, force_w, torque_w)
            except NotImplementedError as e:
                key = ("base_ctrl_not_impl", self.sim_engine, body_id)
                if key not in self._logged_warnings:
                    self._logged_warnings.add(key)
                    self.get_logger().warn(
                        f"Holonomic base control requested for '{name}', but backend '{self.sim_engine}' does not support it: {e}"
                    )
            except Exception as e:
                key = ("base_ctrl_err", body_id, str(e))
                if key not in self._logged_warnings:
                    self._logged_warnings.add(key)
                    self.get_logger().warn(
                        f"Holonomic base control for '{name}' disabled due to error: {e}"
                    )

    def _body_id_by_name(self, name):
        for body_id, body_name in self.bodies.items():
            if body_name == name:
                return body_id
        return None

    def _is_immovable(self, body_id):
        """Tell whether a body is fixed and has no joints; a fixed robot still moves its links."""
        return (self.body_is_static.get(body_id, False)
                and not self.sim.body_joint_names.get(body_id))

    def _warn_once(self, key, text):
        if key not in self._logged_warnings:
            self._logged_warnings.add(key)
            self.get_logger().warn(text)

    def _on_drag_command(self, msg: DragCommand):
        """Start, move or release the viewer drag."""
        if not msg.active:
            self.drag.release()
            return
        body_id = self._body_id_by_name(msg.body)
        if body_id is None:
            self._warn_once(("drag_unknown", msg.body), f"Drag on unknown body '{msg.body}'")
            return
        if self._is_immovable(body_id):
            self._warn_once(("drag_static", msg.body),
                            f"Ignoring drags on static body '{msg.body}'")
            return
        anchor = (msg.anchor.x, msg.anchor.y, msg.anchor.z)
        target = (msg.target.x, msg.target.y, msg.target.z)
        started = self.drag.command(msg.body, msg.link, anchor, target, msg.stiffness_scale,
                                    time.monotonic())
        if started:
            try:
                self._drag_mass = self.sim.get_link_subtree_mass(body_id, msg.link)
            except NotImplementedError:
                self._warn_once(("drag_not_impl", self.sim_engine),
                                f"Engine '{self.sim_engine}' does not support viewer drags")
                self.drag.release()
            except ValueError as e:
                self._warn_once(("drag_link", msg.body, msg.link), f"Drag ignored: {e}")
                self.drag.release()

    def _apply_drag(self):
        """Apply the viewer drag force for this step; it expires without fresh commands."""
        drag = self.drag.drag
        if drag is None:
            return
        body_id = self._body_id_by_name(drag.body)
        if body_id is None or self.drag.expired(time.monotonic()):
            self.drag.release()
            return
        try:
            pos, quat = self.sim.get_link_pose(body_id, drag.link)
            result = self.drag.compute(pos, quat, self._drag_mass, self.timestep)
            if result is not None:
                force, point = result
                self.sim.apply_external_force(body_id, drag.link, force, point)
        except (NotImplementedError, ValueError) as e:
            self._warn_once(("drag_apply", drag.body, drag.link), f"Drag released: {e}")
            self.drag.release()

    def _publish_status(self):
        """Publish SimulationStatus at the status rate, also while paused."""
        now = time.time()
        if now - self._last_status_publish < self._status_period:
            return
        self._last_status_publish = now
        msg = SimulationStatus()
        msg.header.stamp = self.clock.clock
        msg.header.frame_id = "world"
        msg.engine = self.sim_engine
        msg.timestep = float(self.timestep)
        msg.n_substeps = int(self.n_substeps)
        msg.paused = bool(self.is_paused)
        if not self.is_paused and len(self._rt_history) >= 2:
            wall = self._rt_history[-1][0] - self._rt_history[0][0]
            sim = self._rt_history[-1][1] - self._rt_history[0][1]
            if wall > 0.0:
                msg.real_time_factor = sim / wall
                msg.step_rate = (len(self._rt_history) - 1) / wall
        msg.static_bodies = [name for body_id, name in self.bodies.items()
                             if self._is_immovable(body_id)]
        self.pub_sim_status.publish(msg)

    def _srv_set_camera(self, req: SetCamera.Request, res: SetCamera.Response):
        self.get_logger().info("SetCamera service called with:")
        self.get_logger().info(f"   pos: {req.pos}")
        self.get_logger().info(f"   dist: {req.dist}")
        self.get_logger().info(f"   pitch: {req.pitch}")
        self.get_logger().info(f"   yaw: {req.yaw}")
        
        self.mutex.acquire()
        if self.use_gui:
            self.get_logger().info("Calling sim.set_camera() with parameters...")
            self.sim.set_camera(req.pos, req.dist, req.pitch, req.yaw)
        else:
            self.get_logger().warn("Setting camera of a headless simulation. Ignoring request.")
        self.mutex.release()
        res.response_string = "OK"
        self.get_logger().info(f"SRV REQUEST COMPLETED: set_camera(pos={req.pos}, dist={req.dist}, pitch={req.pitch}, yaw={req.yaw})")
        return res

    def _srv_add_body(self, req: AddBody.Request, res: AddBody.Response):
        # Parse joint groups
        joint_groups = dict()
        for j_group in req.joint_groups:
            joint_groups[j_group.group_name] = j_group.joint_indices

        # Get frame_prefix from request (defaults to empty string for backwards compatibility)
        frame_prefix = getattr(req, 'frame_prefix', '')
        
        self.mutex.acquire()
        try:
            body_id = self.add_body(name=req.name,
                                    urdf=req.urdf_file,
                                    position=req.position, orientation=req.orientation,
                                    joint_groups=joint_groups,
                                    joint_values=req.joint_values,
                                    static=req.fixed_base, agent=req.agent,
                                    options=json.loads(req.custom_options),
                                    sensors=json.loads(req.sensors),
                                    frame_prefix=frame_prefix)
        except Exception as error:
            self.get_logger().error(f"Failed to add body '{req.name}': {error}")
            res.body_id = -1
            res.response_string = str(error)
            return res
        finally:
            self.mutex.release()
        res.body_id = body_id
        res.response_string = "OK"
        print(f"SRV REQUEST: add_body(name={req.name}, urdf={req.urdf_file}, frame_prefix='{frame_prefix}')")
        return res

    def _srv_del_body(self, req: RemoveBody.Request, res: RemoveBody.Response):
        if req.body_id in self.bodies.keys():
            self.mutex.acquire()
            try:
                self.remove_body(req.body_id)
                res.response_string = "OK"
            except Exception as error:
                self.get_logger().error(f"Failed to remove body {req.body_id}: {error}")
                res.response_string = str(error)
            finally:
                self.mutex.release()
        else:
            res.response_string = "body_id not found"
        print("SRV REQUEST: remove_body(body_id=%d)" % req.body_id)
        return res

    def _body_id_by_name(self, name):
        return next((body_id for body_id, body_name in self.bodies.items() if body_name == name), None)

    def _srv_attach_body(self, req: AttachBody.Request, res: AttachBody.Response):
        parent_id = self._body_id_by_name(req.parent_body_name)
        child_id = self._body_id_by_name(req.child_body_name)
        if parent_id is None or child_id is None:
            missing = req.parent_body_name if parent_id is None else req.child_body_name
            res.success = False
            res.response_string = f"body '{missing}' not found"
            return res
        with self.mutex:
            try:
                self.sim.attach_body(parent_id, req.parent_link_name, child_id, req.child_link_name,
                                     disable_collisions=req.disable_collisions,
                                     max_force=req.max_force if req.max_force > 0 else None)
                self.attached_bodies[child_id] = parent_id
                res.success = True
                res.response_string = "OK"
            except (ValueError, NotImplementedError) as error:
                res.success = False
                res.response_string = str(error) or f"attach_body not supported by '{self.sim_engine}'"
        self.get_logger().info(
            f"attach_body({req.parent_body_name}/{req.parent_link_name or '<base>'} <- "
            f"{req.child_body_name}/{req.child_link_name or '<base>'}): {res.response_string}")
        return res

    def _srv_detach_body(self, req: DetachBody.Request, res: DetachBody.Response):
        child_id = self._body_id_by_name(req.child_body_name)
        if child_id is None:
            res.success = False
            res.response_string = f"body '{req.child_body_name}' not found"
            return res
        with self.mutex:
            try:
                detached = self.sim.detach_body(child_id)
                self.attached_bodies.pop(child_id, None)
                res.success = True
                res.response_string = "OK" if detached else "not attached"
            except NotImplementedError:
                res.success = False
                res.response_string = f"detach_body not supported by '{self.sim_engine}'"
        self.get_logger().info(f"detach_body({req.child_body_name}): {res.response_string}")
        return res

    def _srv_pause(self, req: Empty.Request, resp: Empty.Response):
        self.mutex.acquire()
        self.pause()
        self.mutex.release()
        print("SRV REQUEST: pause()")
        return resp

    def _srv_resume(self, req: Empty.Request, resp: Empty.Response):
        self.mutex.acquire()
        self.unpause()
        self.mutex.release()
        print("SRV REQUEST: unpause()")
        return resp

    def _srv_reset(self, req: Empty.Request, resp: Empty.Response):
        self.mutex.acquire()
        self.reset()
        self.mutex.release()
        print("SRV REQUEST: reset()")
        return resp

    def _srv_set_model_joints(self, req: SetBodyJoints.Request, res: SetBodyJoints.Response):
        print(f"SRV REQUEST: set_model_joints({req.body_id}, {req.joint_indices}, {req.joint_values})")
        self.command_hold.clear_body(req.body_id)
        self.sim.set_body_joints(req.body_id, req.joint_indices, req.joint_values)
        joint_vals = self.sim.get_body_joints(req.body_id, req.joint_indices)
        print("SRV REQUEST EXECUTED: set_model_joints(%d, " % req.body_id, joint_vals, ")")
        res.joint_values = joint_vals
        return res

    def _srv_set_body_pose(self, req: SetBodyPose.Request, res: SetBodyPose.Response):
        if len(req.position) != 3 or len(req.orientation) != 4:
            res.success = False
            res.response_string = 'position must have 3 values and orientation must have 4 values'
            return res

        body_id = next(
            (candidate_id for candidate_id, name in self.bodies.items()
             if name == req.body_name),
            None,
        )
        if body_id is None:
            res.success = False
            res.response_string = f"body '{req.body_name}' not found"
            return res

        self.mutex.acquire()
        try:
            self.sim.set_body_pose(body_id, req.position, req.orientation)
            res.success = True
            res.response_string = 'OK'
        except Exception as error:
            self.get_logger().error(
                f"Failed to set pose for body '{req.body_name}': {error}")
            res.success = False
            res.response_string = str(error)
        finally:
            self.mutex.release()
        return res

    def _srv_build_simulation(self, req: Trigger.Request, res: Trigger.Response):
        res.success = True
        self.get_logger().info("Building simulation...")
        try:
            t_ini = time.time()
            self.sim.build()
            provider_clock = self.sim.get_sim_clock()
            if provider_clock is not None:
                self.sim_time = float(provider_clock.sec) + float(provider_clock.nanosec) / 1e9
                self.clock.clock = provider_clock
            res.message = f"Simulation built in {time.time() - t_ini:.3f} seconds"
        except Exception as e:
            res.success = False
            res.message = f"Failed to build simulation: {e}"
        self.get_logger().info(f"Build simulation done: {res.message}")

        # Auto-unpause after a successful build if the simulation was auto-paused
        # for a build-required backend and the user did NOT explicitly start paused.
        if res.success and self._auto_paused_for_build and not self._user_requested_paused:
            self.is_paused = False
            self._auto_paused_for_build = False
            self.get_logger().info(
                "Auto-unpausing simulation after successful build. "
                "(To keep simulation paused after build, launch with paused:=true)"
            )
        elif res.success and self._user_requested_paused:
            self.get_logger().info(
                "Simulation built but remains paused (started with paused:=true). "
                "Call the unpause service to start."
            )

        # Always save the initial state after a successful build so that
        # the /reset service can restore all bodies to their original poses.
        if res.success:
            self.sim.save_state()
            self.is_saved = True
            self.get_logger().info(
                "Initial simulation state saved (available via /reset service)."
            )

        return res

    # # TODO: Low. Make a visualization of the joint state made of a text marker that displays pos, vel, eff and that is
    # #  placed close to the joint. Add a visual marker shaped like a circle perpendicular to the joint axis that
    # #  graphically displays the magnitude of velocities and efforts on each joint. This needs a mapping from joints
    # #  to frame names and access to the revolution axis of each joint. It can be extracted from the URDF.
    # #  In the mean time the individual publication of joint pos, vel and eff is used by Rviz 2D pie chart plugin
    # #  to visualize the joint state
    # def _make_js_markers(self, name, js, color=(1, 1, 1, 1), size=0.05):
    #     if js is not None:
    #         msg = "\n ".join([" %s | pos: %6.3f | vel: %6.3f | eff: %6.3f" %
    #                           (js["names"][i], js["pos"][i], js["vel"][i], js["eff"][i])
    #                           for i in range(len(js["names"]))])
    #
    #         m = Marker()
    #         m.color.r = color[0]
    #         m.color.g = color[1]
    #         m.color.b = color[2]
    #         m.color.a = color[3]
    #         m.pose.position.x = -2.0
    #         m.scale.z = size
    #         m.header.frame_id = "world"
    #         m.header.stamp = rospy.Time.now()
    #         m.ns = self.ns + "/joint_state"
    #         m.type = Marker.TEXT_VIEW_FACING
    #         m.action = Marker.ADD
    #         m.text = msg
    #         return [m]
    #     return []
    #
    # # TODO: Low IMPLEMENT as a requirement for _make_js_markers
    # def _parse_urdf(self, urdf):
    #     self.joint_frame_names = dict()  # {body_id: {joint: frame_id, joint2: frame_id2, ...}}
    #     self.joint_axis = dict()  # {body_id: {joint: axis, joint2: axis2, ...}}
    #     pass

    # TODO: MAKE GENERIC IMPLEMENTATION. THE INDEXING (e.g. c[5][0]) IS CUSTOM MADE FOR CONTACTS REPORTED BY PYBULLET
    def _make_contacts_markers(self, contacts, color=(0., 0., 1., 1.), size=0.005):
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "world"
        m.ns = self.ns + "/contacts"
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r = color[0]
        m.color.g = color[1]
        m.color.b = color[2]
        m.color.a = color[3]
        m.scale.x = size

        for contact in contacts:
            position = np.asarray(contact.get('position', [0.0, 0.0, 0.0]), dtype=float)
            normal = np.asarray(contact.get('normal', [0.0, 0.0, 1.0]), dtype=float)
            endpoint = position + normal * 0.05
            p1 = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
            p2 = Point(x=float(endpoint[0]), y=float(endpoint[1]), z=float(endpoint[2]))
            m.points.append(p1)
            m.points.append(p2)
        return m

    def _update_debug_markers(self):
        max_debug_rate_hz = 30.0
        if self.timestep > 0.0:
            max_debug_rate_hz = min(max_debug_rate_hz, 1.0 / self.timestep)

        now = time.time()
        if now - self._last_debug_markers_publish < 1.0 / max_debug_rate_hz:
            return
        self._last_debug_markers_publish = now

        ms = MarkerArray()
        active_keys = set()

        # TODO: Enable when the js markers are implemented (see todo in _make_js_markers). In the meantime individual
        #  publishers are used to be displayed in the HUD provided by the jsk rviz plugins
        # Get joint states
        # for body_id, js in self.body_joint_states.items():
        #     ms.markers.extend(self._make_js_markers(self.bodies[body_id], js))

        # Publish only non-agent object markers for RViz world visualization.
        for body_id, body_name in self.bodies.items():
            if self.body_is_agent.get(body_id, False):
                continue

            is_static = self.body_is_static.get(body_id, False)
            ns = "static_objects" if is_static else "dynamic_objects"
            frame_ns = "static_objects_frames" if is_static else "dynamic_objects_frames"
            links_info = self.sim.get_links_info(body_id)
            for link_idx, link_info in enumerate(links_info):
                link_name = link_info.get('name', f'link_{link_idx}')
                marker_key = f"mesh:{body_id}:{link_name}:{link_idx}"
                marker_id = self._stable_marker_id(ns, marker_key)
                marker = self._make_object_link_marker(ns, marker_id, body_id, link_info)
                if marker is None:
                    continue
                ms.markers.append(marker)
                active_keys.add((ns, marker_id))

            body_state = self.sim.body_states.get(body_id)
            if body_state and len(body_state) > 0:
                frame_pose = np.array(body_state[0], dtype=float)
            elif links_info:
                first = links_info[0]
                frame_pose = np.array([
                    float(first['position'][0]),
                    float(first['position'][1]),
                    float(first['position'][2]),
                    float(first['orientation'][0]),
                    float(first['orientation'][1]),
                    float(first['orientation'][2]),
                    float(first['orientation'][3]),
                ], dtype=float)
            else:
                frame_pose = None

            if frame_pose is not None:
                frame_key = f"frame:{body_id}:{body_name}"
                frame_id = self._stable_marker_id(frame_ns, frame_key)
                frame_marker = self._make_object_frame_marker(frame_ns, frame_id, frame_pose)
                ms.markers.append(frame_marker)
                active_keys.add((frame_ns, frame_id))

        # Get contacts
        # contacts = self.sim.get_contacts()
        # m = self._make_contacts_markers(contacts, color=(1., 0., 0., 1.))
        # ms.markers.append(m)

        stale_keys = self._debug_marker_prev_keys - active_keys
        for stale_ns, stale_id in stale_keys:
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = "world"
            marker.ns = stale_ns
            marker.id = stale_id
            marker.action = Marker.DELETE
            ms.markers.append(marker)

        self._debug_marker_prev_keys = active_keys
        self.dbg_markers = ms
        self._dbg_markers_pending = True

    @staticmethod
    def _stable_marker_id(namespace: str, key: str) -> int:
        crc = zlib.crc32(f"{namespace}:{key}".encode("utf-8"))
        return int(crc & 0x7FFFFFFF)

    def _resolve_marker_mesh_resource(self, body_id: int, mesh_path_raw):
        if mesh_path_raw is None:
            return None

        mesh_path = mesh_path_raw.decode("utf-8") if isinstance(mesh_path_raw, bytes) else str(mesh_path_raw)
        mesh_path = mesh_path.strip()
        if mesh_path == "":
            return None

        if mesh_path.startswith("primitive:"):
            return mesh_path
        if mesh_path.startswith("file://") or mesh_path.startswith("package://"):
            return mesh_path

        if os.path.isabs(mesh_path):
            return f"file://{mesh_path}"

        urdf_path = self.body_urdf_paths.get(body_id, "")
        if urdf_path:
            base_dir = os.path.dirname(urdf_path)
            candidate = os.path.normpath(os.path.join(base_dir, mesh_path))
            if os.path.exists(candidate):
                return f"file://{candidate}"

        if os.path.exists(mesh_path):
            return f"file://{os.path.abspath(mesh_path)}"

        warn_key = ("unresolved_marker_mesh", body_id, mesh_path)
        if warn_key not in self._logged_warnings:
            self._logged_warnings.add(warn_key)
            self.get_logger().warn(
                f"Could not resolve mesh path for MarkerArray publication (body_id={body_id}): {mesh_path}"
            )
        return None

    @staticmethod
    def _compose_pose(base_pose, offset_pose):
        base = tfu.pose_np_to_mat(np.asarray(base_pose, dtype=float))
        offset = tfu.pose_np_to_mat(np.asarray(offset_pose, dtype=float))
        return tfu.mat_to_pose(base @ offset)

    def _make_object_link_marker(self, namespace: str, marker_id: int, body_id: int, link_info: dict):
        link_pose = np.array([
            float(link_info['position'][0]),
            float(link_info['position'][1]),
            float(link_info['position'][2]),
            float(link_info['orientation'][0]),
            float(link_info['orientation'][1]),
            float(link_info['orientation'][2]),
            float(link_info['orientation'][3]),
        ], dtype=float)
        visual_offset = np.array([
            float(link_info.get('visual_offset_position', [0.0, 0.0, 0.0])[0]),
            float(link_info.get('visual_offset_position', [0.0, 0.0, 0.0])[1]),
            float(link_info.get('visual_offset_position', [0.0, 0.0, 0.0])[2]),
            float(link_info.get('visual_offset_orientation', [0.0, 0.0, 0.0, 1.0])[0]),
            float(link_info.get('visual_offset_orientation', [0.0, 0.0, 0.0, 1.0])[1]),
            float(link_info.get('visual_offset_orientation', [0.0, 0.0, 0.0, 1.0])[2]),
            float(link_info.get('visual_offset_orientation', [0.0, 0.0, 0.0, 1.0])[3]),
        ], dtype=float)

        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = "world"
        marker.ns = namespace
        marker.id = marker_id
        marker.action = Marker.ADD
        marker.pose = self._compose_pose(link_pose, visual_offset)
        marker.color.a = 1.0

        scale = link_info.get('scale', [1.0, 1.0, 1.0])
        marker.scale.x = max(1e-4, float(scale[0]))
        marker.scale.y = max(1e-4, float(scale[1]))
        marker.scale.z = max(1e-4, float(scale[2]))

        mesh_resource = self._resolve_marker_mesh_resource(body_id, link_info.get('mesh_path', ''))
        if mesh_resource is None:
            return None

        if mesh_resource.startswith("primitive:"):
            primitive = mesh_resource.split(":", 1)[1]
            if primitive == "box":
                marker.type = Marker.CUBE
            elif primitive == "sphere":
                marker.type = Marker.SPHERE
            elif primitive in ("cylinder", "capsule"):
                marker.type = Marker.CYLINDER
            else:
                warn_key = ("unsupported_marker_primitive", body_id, primitive)
                if warn_key not in self._logged_warnings:
                    self._logged_warnings.add(warn_key)
                    self.get_logger().warn(
                        f"Unsupported primitive marker type '{primitive}' for body_id={body_id}; skipping marker"
                    )
                return None
            marker.color.r = 0.75
            marker.color.g = 0.75
            marker.color.b = 0.75
            return marker

        marker.type = Marker.MESH_RESOURCE
        marker.mesh_resource = mesh_resource
        marker.mesh_use_embedded_materials = True
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        return marker

    def _make_object_frame_marker(self, namespace: str, marker_id: int, frame_pose: np.ndarray):
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = "world"
        marker.ns = namespace
        marker.id = marker_id
        marker.action = Marker.ADD
        marker.type = Marker.LINE_LIST
        marker.pose = tfu.pose_np_to_pose(frame_pose)
        marker.scale.x = 0.004
        marker.color.a = 1.0

        axis_length = 0.08
        origin = Point()
        origin.x = 0.0
        origin.y = 0.0
        origin.z = 0.0
        x_axis = Point()
        x_axis.x = axis_length
        x_axis.y = 0.0
        x_axis.z = 0.0
        y_axis = Point()
        y_axis.x = 0.0
        y_axis.y = axis_length
        y_axis.z = 0.0
        z_axis = Point()
        z_axis.x = 0.0
        z_axis.y = 0.0
        z_axis.z = axis_length
        marker.points = [origin, x_axis, origin, y_axis, origin, z_axis]

        red = ColorRGBA()
        red.r = 1.0
        red.g = 0.0
        red.b = 0.0
        red.a = 1.0
        green = ColorRGBA()
        green.r = 0.0
        green.g = 1.0
        green.b = 0.0
        green.a = 1.0
        blue = ColorRGBA()
        blue.r = 0.0
        blue.g = 0.5
        blue.b = 1.0
        blue.a = 1.0
        marker.colors = [red, red, green, green, blue, blue]
        return marker

    def _publish_simulation_state(self):
        # Rate limit simulation state publishing to 30Hz (it's expensive and doesn't need to be faster)
        if not hasattr(self, '_last_sim_state_publish'):
            self._last_sim_state_publish = 0
            # Pre-allocated message pool to avoid per-frame allocations
            self._sim_state_msg = SimulationState()
            self._sim_obj_pool = {}     # body_id -> SimulationObject (reused)
            self._sim_link_pool = {}    # body_id -> [SimulationLink, ...] (reused)
            self._contact_pool = []     # [ContactInfo, ...] (grows to max contacts)
        current_time = time.time()
        if current_time - self._last_sim_state_publish < 1.0 / self.simulation_state_rate:
            return
        self._last_sim_state_publish = current_time
        
        msg = self._sim_state_msg
        msg.header.stamp = self.clock.clock
        msg.header.frame_id = "world"
        # Clear the objects list but reuse the message container
        del msg.objects[:]
        
        for body_id, name in self.bodies.items():
            # Reuse or create SimulationObject for this body
            if body_id not in self._sim_obj_pool:
                self._sim_obj_pool[body_id] = SimulationObject()
                self._sim_link_pool[body_id] = []
            sim_obj = self._sim_obj_pool[body_id]
            sim_obj.body_id = int(body_id)
            sim_obj.name = name
            sim_obj.urdf_path = self.body_urdf_paths.get(body_id, "")
            del sim_obj.links[:]

            body_links = self.sim.get_links_info(body_id)
            # Grow link pool if needed
            pool = self._sim_link_pool[body_id]
            while len(pool) < len(body_links):
                pool.append(SimulationLink())
            
            for i, l_info in enumerate(body_links):
                link = pool[i]
                link.name = l_info['name']
                link.pose.position.x = float(l_info['position'][0])
                link.pose.position.y = float(l_info['position'][1])
                link.pose.position.z = float(l_info['position'][2])
                link.pose.orientation.x = float(l_info['orientation'][0])
                link.pose.orientation.y = float(l_info['orientation'][1])
                link.pose.orientation.z = float(l_info['orientation'][2])
                link.pose.orientation.w = float(l_info['orientation'][3])
                link.scale.x = float(l_info['scale'][0])
                link.scale.y = float(l_info['scale'][1])
                link.scale.z = float(l_info['scale'][2])
                link.mesh_resource = l_info['mesh_path'] if 'mesh_path' in l_info else ""
                
                if 'visual_offset_position' in l_info:
                    link.visual_offset.position.x = float(l_info['visual_offset_position'][0])
                    link.visual_offset.position.y = float(l_info['visual_offset_position'][1])
                    link.visual_offset.position.z = float(l_info['visual_offset_position'][2])
                
                if 'visual_offset_orientation' in l_info:
                    link.visual_offset.orientation.x = float(l_info['visual_offset_orientation'][0])
                    link.visual_offset.orientation.y = float(l_info['visual_offset_orientation'][1])
                    link.visual_offset.orientation.z = float(l_info['visual_offset_orientation'][2])
                    link.visual_offset.orientation.w = float(l_info['visual_offset_orientation'][3])
                else:
                    link.visual_offset.orientation.w = 1.0

                sim_obj.links.append(link)
            msg.objects.append(sim_obj)
            
        # Contacts — reuse pooled ContactInfo messages
        del msg.contacts[:]
        contacts = self.sim.get_contacts()
        # Grow contact pool if needed
        while len(self._contact_pool) < len(contacts):
            self._contact_pool.append(ContactInfo())
        
        for i, c in enumerate(contacts):
            c_msg = self._contact_pool[i]
            c_msg.position.x = c['position'][0]
            c_msg.position.y = c['position'][1]
            c_msg.position.z = c['position'][2]
            c_msg.normal.x = c['normal'][0]
            c_msg.normal.y = c['normal'][1]
            c_msg.normal.z = c['normal'][2]
            c_msg.wrench.force.x = c['force'][0]
            c_msg.wrench.force.y = c['force'][1]
            c_msg.wrench.force.z = c['force'][2]
            c_msg.wrench.torque.x = c['torque'][0]
            c_msg.wrench.torque.y = c['torque'][1]
            c_msg.wrench.torque.z = c['torque'][2]
            c_msg.body_a = c['body_a']
            c_msg.body_b = c['body_b']
            c_msg.link_a = c.get('link_a', "")
            c_msg.link_b = c.get('link_b', "")
            c_msg.frame_id = c.get('frame_id', "world")
            msg.contacts.append(c_msg)

        if len(self.bodies) > 0 and len(msg.objects) == 0:
             if "empty_state" not in self._logged_warnings:
                 self.get_logger().warn("Simulation has bodies but SimulationState is empty!")
                 self._logged_warnings.add("empty_state")
        elif len(self.bodies) > 0:
             # Check if we are publishing empty objects (no links)
             total_links = sum(len(obj.links) for obj in msg.objects)
             if total_links == 0:
                 if "no_links" not in self._logged_warnings:
                     self.get_logger().warn("SimulationState published but no links/meshes found for any object. Is PyrenderManager initialized and URDFs loaded correctly?")
                     self._logged_warnings.add("no_links")

        self.pub_sim_state.publish(msg)

    class StatePublisher:
        def __init__(self, node, namespace, body_id, body_name, rate=250.0, base_frame="world",
                     mesh_path=None, coll_path=None, is_actor=False, base_link="base_link",
                     frame_prefix="", urdf_path=None, publish_root_tf=True):
            """
            State publisher for a simulated body's TF frames.
            
            Args:
                node: ROS2 node instance
                namespace: Topic namespace for publishing
                body_id: Unique identifier for the body in simulation
                body_name: Name of the body (used for TF frame naming)
                rate: Publishing rate in Hz
                base_frame: Parent frame for the body's root TF
                mesh_path: Path to visual mesh file
                coll_path: Path to collision mesh file
                is_actor: Whether this body is a controlled agent
                base_link: Name of the base link for actors (unprefixed URDF link name)
                frame_prefix: Prefix to add to all TF frame names (e.g., 'r1_' for multi-robot)
                urdf_path: Original URDF used to publish fixed joints for prefixed objects
            """
            self.node = node
            self.ns = namespace
            self.id = body_id
            self.pub = self.node.create_publisher(Marker, self.ns, qos_profile=rclpy.qos.qos_profile_system_default)

            self.t_delta = rclpy.duration.Duration(seconds=0, nanoseconds=(1.0 / rate) * 1e9)
            self.last_pub_t = self.node.get_clock().now()
            self.br = tf2_ros.TransformBroadcaster(self.node)
            self.name = body_name
            self.frame_prefix = frame_prefix
            self.base_frame_id = base_frame
            self.mesh_path = self._check_mesh_file(mesh_path)
            self.coll_path = self._check_mesh_file(coll_path)
            self.is_actor = is_actor
            self.publish_root_tf = bool(publish_root_tf)
            # Store the prefixed base_link for TF publishing
            self.base_link_unprefixed = base_link
            self.base_link = f"{frame_prefix}{base_link}" if frame_prefix and base_link else base_link
            self.static_br = None
            if not is_actor and frame_prefix and urdf_path:
                self._publish_fixed_joint_transforms(urdf_path)

        def _publish_fixed_joint_transforms(self, urdf_path):
            transforms = []
            stamp = self.node.get_clock().now().to_msg()
            for parent, child, xyz, quaternion in parse_fixed_joint_transforms(
                    urdf_path, self.frame_prefix):
                transform = tf2_ros.TransformStamped()
                transform.header.stamp = stamp
                transform.header.frame_id = parent
                transform.child_frame_id = child
                transform.transform.translation.x = xyz[0]
                transform.transform.translation.y = xyz[1]
                transform.transform.translation.z = xyz[2]
                transform.transform.rotation.x = quaternion[0]
                transform.transform.rotation.y = quaternion[1]
                transform.transform.rotation.z = quaternion[2]
                transform.transform.rotation.w = quaternion[3]
                transforms.append(transform)
            if transforms:
                self.static_br = tf2_ros.StaticTransformBroadcaster(self.node)
                self.static_br.sendTransform(transforms)

        def _check_mesh_file(self, file):
            if file is not None:
                file = file.decode("utf-8")

            if file is not None and ".obj" in file:
                if file in _MESH_FILE_CACHE:
                    return _MESH_FILE_CACHE[file]
                resolved = self._resolve_obj_mesh(file)
                _MESH_FILE_CACHE[file] = resolved
                return resolved

            return file

        def _resolve_obj_mesh(self, file):
            self.node.get_logger().warn(
                ".obj format not supported by RViz markers. Trying .dae or .stl extension instead.")
            if os.path.exists(file.replace(".obj", ".dae")):
                file = file.replace(".obj", ".dae")
                self.node.get_logger().warn(".dae version found. Using it instead: %s" % file)
            elif os.path.exists(file.replace(".obj", ".stl")):
                self.node.get_logger().warn(".stl version found. Using it instead.")
                file = file.replace(".obj", ".stl")
                self.node.get_logger().warn(".stl version found. Using it instead: %s" % file)
            else:
                self.node.get_logger().warn(
                    ".obj format not supported by RViz markers. Make a copy in .dae format or .stl and " +
                    "place it in the same location. Failed to load file: %s" % file)
                file = None
            return file

        def make_collision_marker(self):
            if self.coll_path is not None:
                coll_transform = self.node.sim.get_body_collision_transform(self.id)
                marker_msg = Marker()
                marker_msg.header.stamp = self.node.get_clock().now().to_msg()
                marker_msg.action = marker_msg.ADD
                marker_msg.type = marker_msg.MESH_RESOURCE
                marker_msg.ns = "objects_coll" if not self.is_actor else "actors_coll"
                marker_msg.id = self.id
                # Use prefixed frame name for multi-robot support
                marker_msg.header.frame_id = f"{self.frame_prefix}{self.name}" if self.frame_prefix else self.name
                marker_msg.pose = tfu.pose_np_to_pose(coll_transform)
                marker_msg.mesh_resource = "file://" + self.coll_path
                marker_msg.mesh_use_embedded_materials = True
                marker_msg.scale.x = 1.
                marker_msg.scale.y = 1.
                marker_msg.scale.z = 1.
                marker_msg.color.a = 1.
                return marker_msg
            return None


        def make_geom_marker(self):
            if self.mesh_path is not None:
                # Get the visual mesh transform from the simulation engine
                visual_transform = self.node.sim.get_body_visual_transform(self.id)
                marker_msg = Marker()
                marker_msg.header.stamp = self.node.get_clock().now().to_msg()
                marker_msg.action = marker_msg.ADD
                marker_msg.type = marker_msg.MESH_RESOURCE
                marker_msg.ns = "objects" if not self.is_actor else "actors"
                marker_msg.id = self.id
                # Use prefixed frame name for multi-robot support
                marker_msg.header.frame_id = f"{self.frame_prefix}{self.name}" if self.frame_prefix else self.name
                marker_msg.pose = tfu.pose_np_to_pose(visual_transform)
                marker_msg.pose.orientation.w = 1.0
                marker_msg.mesh_resource = "file://" + self.mesh_path
                marker_msg.mesh_use_embedded_materials = True
                marker_msg.scale.x = 1.
                marker_msg.scale.y = 1.
                marker_msg.scale.z = 1.
                marker_msg.color.a = 1.
                return marker_msg
            return None

        def publish(self, state):
            if (self.node.get_clock().now() - self.last_pub_t) >= self.t_delta:
                self.last_pub_t = self.node.get_clock().now()
                
                # Validate state to prevent NaN quaternions
                if state is None or len(state) == 0:
                    print(f"⚠️  Warning: Cannot publish - state is None or empty for {self.name}")
                    return
                
                pose_data = state[0]
                if len(pose_data) < 7:
                    print(f"⚠️  Warning: Cannot publish - invalid pose data length {len(pose_data)} for {self.name}")
                    return
                
                # Check for NaN values
                if np.any(np.isnan(pose_data)):
                    print(f"⚠️  Warning: Cannot publish - NaN values in pose for {self.name}")
                    print(f"   Pose data: {pose_data}")
                    return
                
                if not self.publish_root_tf:
                    return
                tf_msg = tf2_ros.TransformStamped()
                tf_msg.header.stamp = self.node.get_clock().now().to_msg()
                tf_msg.header.frame_id = self.base_frame_id
                # For non-actors (objects), apply frame_prefix to the body name
                # For actors (robots), use the already-prefixed base_link
                if self.is_actor:
                    tf_msg.child_frame_id = self.base_link
                elif self.frame_prefix and self.base_link:
                    tf_msg.child_frame_id = self.base_link
                else:
                    tf_msg.child_frame_id = f"{self.frame_prefix}{self.name}" if self.frame_prefix else self.name

                # Check that the parent and child frames are not the same
                if tf_msg.child_frame_id == tf_msg.header.frame_id:
                    return

                # print(f"Publishing state for {self.name}")
                # print(f"State: {state}")

                tf_msg.transform.translation.x = float(pose_data[0])
                tf_msg.transform.translation.y = float(pose_data[1])
                tf_msg.transform.translation.z = float(pose_data[2])
                tf_msg.transform.rotation.x = float(pose_data[3])
                tf_msg.transform.rotation.y = float(pose_data[4])
                tf_msg.transform.rotation.z = float(pose_data[5])
                tf_msg.transform.rotation.w = float(pose_data[6])
                self.br.sendTransform(tf_msg)

        def print(self, state):
            # Note: state[0] is base link, state[1..n] are child links (PyBullet links 0..n-1)
            def link_label(i):
                return "base " if i == 0 else "link %02d" % (i - 1)
            print("Id:", self.id,
                  "Name:", self.ns, "\n",
                  "\n ".join(["  |-- %s | pos: %6.3f %6.3f %6.3f | rot: %6.3f %6.3f %6.3f %6.3f" %
                              (link_label(i), val[0], val[1], val[2], val[3], val[4], val[5], val[6])
                              for i, val in enumerate(state)]))


    class ForceSensorPublisher:
        def __init__(self,
                     node: rclpy.node.Node,
                     namespace: str,
                     sensor: GenericSimulatedFTSensor,
                     rate: float = 120.0,
                     frame_prefix: str = ""):
            """
            Publisher for force/torque sensor data.
            
            Args:
                node: ROS2 node instance
                namespace: Topic namespace for publishing
                sensor: The simulated FT sensor instance
                rate: Publishing rate in Hz
                frame_prefix: Prefix for TF frames (e.g., 'r1_' for multi-robot support)
            """
            self.node = node
            self.ns = namespace
            self.sensor = sensor
            self.frame_prefix = frame_prefix
            self.pub = self.node.create_publisher(WrenchStamped, self.ns, qos_profile=rclpy.qos.qos_profile_system_default)
            self.wrench = WrenchStamped()
            self.wrench.header.stamp = self.node.get_clock().now().to_msg()
            # Apply frame_prefix to the sensor's frame_id for multi-robot support.
            # Skip if the frame_id already contains the prefix (e.g. the YAML
            # config expanded ${robot_name}_ft_frame → "panda_umi_ft_frame"
            # which already matches the TF tree produced by the URDF).
            base_frame_id = sensor.frame_id
            if frame_prefix and not base_frame_id.startswith(frame_prefix):
                self.wrench.header.frame_id = f"{frame_prefix}{base_frame_id}"
            else:
                self.wrench.header.frame_id = base_frame_id
            self.t_delta = rclpy.duration.Duration(seconds=0, nanoseconds=(1.0 / rate) * 1e9)

        def publish(self):
            wrench = self.sensor.data
            if (self.node.get_clock().now() - rclpy.time.Time.from_msg(self.wrench.header.stamp)) > self.t_delta:
                self.wrench.header.stamp = self.node.get_clock().now().to_msg()
                self.wrench.wrench.force.x = float(wrench[0])
                self.wrench.wrench.force.y = float(wrench[1])
                self.wrench.wrench.force.z = float(wrench[2])
                self.wrench.wrench.torque.x = float(wrench[3])
                self.wrench.wrench.torque.y = float(wrench[4])
                self.wrench.wrench.torque.z = float(wrench[5])
                self.pub.publish(self.wrench)

    class JointStatePublisher:
        def __init__(self, node, namespace, body_id, rate=120.0, enable_individual_publishers=False, joint_groups=None):
            self.ns = namespace
            self.node = node
            self.id = body_id
            self.group_pubs = dict()
            self.group_pubs_joint_indices = dict()
            self.group_js = dict()  # Pre-allocated JointState per group
            if joint_groups is not None:
                for group_name, joint_indices in joint_groups.items():
                    self.group_pubs[group_name] = self.node.create_publisher(
                        JointState,
                        self.ns + "/" + group_name + "/joint_states",
                        qos_profile=rclpy.qos.qos_profile_system_default
                    )
                    self.group_pubs_joint_indices[group_name] = joint_indices
                    self.group_js[group_name] = JointState()  # Pre-allocate

            self.debug_pubs = enable_individual_publishers
            self.individual_pos_pubs = dict()
            self.individual_vel_pubs = dict()
            self.individual_eff_pubs = dict()
            self.last_pub_time = self.node.get_clock().now()
            # The gate uses the wall clock: the node clock follows /clock, which advances in steps of
            # several physics steps and would halve the publish rate.
            self.gate_period = 1.0 / rate
            self.last_gate_time = time.monotonic()

        def publish(self, joint_state):
            now_wall = time.monotonic()
            if now_wall - self.last_gate_time >= self.gate_period:
                self.last_gate_time = now_wall
                if len(self.individual_pos_pubs) == 0 and self.debug_pubs:
                    for i in range(len(joint_state["names"])):
                        self.individual_pos_pubs[joint_state["names"][i]] = \
                            self.node.create_publisher(Float32,
                                                       self.ns + "/pos/" + joint_state["names"][i],
                                                       qos_profile=rclpy.qos.qos_profile_system_default)

                        self.individual_vel_pubs[joint_state["names"][i]] = \
                            self.node.create_publisher(Float32,
                                                       self.ns + "/vel/" + joint_state["names"][i],
                                                       qos_profile=rclpy.qos.qos_profile_system_default)

                        self.individual_eff_pubs[joint_state["names"][i]] = \
                            self.node.create_publisher(Float32,
                                                       self.ns + "/eff/" + joint_state["names"][i],
                                                       qos_profile=rclpy.qos.qos_profile_system_default)

                self.last_pub_time = self.node.get_clock().now()

                for group_name, joint_indices in self.group_pubs_joint_indices.items():
                    js = self.group_js[group_name]
                    js.header.stamp = self.last_pub_time.to_msg()
                    js.name = [joint_state["names"][i] for i in joint_indices]
                    js.position = [joint_state["pos"][i] for i in joint_indices]
                    js.velocity = [joint_state["vel"][i] for i in joint_indices]
                    js.effort = [joint_state["eff"][i] for i in joint_indices]
                    self.group_pubs[group_name].publish(js)

                if self.debug_pubs:
                    for i, name in enumerate(joint_state["names"]):
                        msg = Float32()
                        msg.data = joint_state["pos"][i]
                        self.individual_pos_pubs[name].publish(msg)
                    for i, name in enumerate(joint_state["names"]):
                        msg = Float32()
                        msg.data = joint_state["vel"][i]
                        self.individual_vel_pubs[name].publish(msg)
                    for i, name in enumerate(joint_state["names"]):
                        msg = Float32()
                        msg.data = joint_state["eff"][i]
                        self.individual_eff_pubs[name].publish(msg)

        def print(self, joint_state):
            print("Id:", self.id, "Name:", self.ns, "\n",
                  "\n ".join(["  |-- joint %02d | pos: %6.3f | vel: %6.3f | eff: %6.3f" %
                              (i, val["pos"], val["vel"], val["eff"])
                              for i, val in enumerate(joint_state)]))

    class JointsCommandSubscriber:
        def __init__(self, node, namespace, body_id, joint_indices, cmd_timeout=0.1, joint_names=None, mimic_map=None):
            self.node = node
            self.joint_indices = joint_indices
            self.body_id = body_id
            self.namespace = namespace  # Store for telemetry display
            self.joint_names = list(joint_names) if joint_names is not None else [str(i) for i in joint_indices]
            self.mimic_map = dict(mimic_map) if mimic_map is not None else {}
            # Use system default QoS for compatibility with ros2_control
            self.sub_pos = self.node.create_subscription(Float64MultiArray,
                                                         namespace + "/joint_pos_cmd",
                                                         self.callback_pos,
                                                         qos_profile=rclpy.qos.qos_profile_system_default)
            self.sub_vel = self.node.create_subscription(Float64MultiArray,
                                                         namespace + "/joint_vel_cmd",
                                                         self.callback_vel,
                                                         qos_profile=rclpy.qos.qos_profile_system_default)
            self.sub_eff = self.node.create_subscription(Float64MultiArray,
                                                         namespace + "/joint_eff_cmd",
                                                         self.callback_eff,
                                                         qos_profile=rclpy.qos.qos_profile_system_default)

            self.cmd_stamp = np.array([get_time_secs(self.node), get_time_secs(self.node), get_time_secs(self.node)])
            self.cmd = np.array([None, None, None])
            self.cmd_timeout = cmd_timeout
            self.cmd_types = ["joint_pos", "joint_vel", "joint_eff"]
            self.active_cmd_type = self.cmd_types[1]
            self.has_received_cmd = False

        def reset(self):
            now = get_time_secs(self.node)
            self.cmd_stamp = np.array([now, now, now])
            self.cmd = np.array([None, None, None])
            self.has_received_cmd = False

        def expand_command(self, cmd):
            if len(cmd) == len(self.joint_indices):
                return list(cmd)

            driver_indices = [idx for idx in range(len(self.joint_indices)) if idx not in self.mimic_map]
            if len(cmd) != len(driver_indices):
                self.node.get_logger().warn(
                    f"Ignoring received joint command of length {len(cmd)} but expected "
                    f"{len(self.joint_indices)} total joints or {len(driver_indices)} actuated joints "
                    f"for body id {self.body_id} on {self.namespace}."
                )
                return None

            expanded = [None] * len(self.joint_indices)
            for driver_idx, value in zip(driver_indices, cmd):
                expanded[driver_idx] = value

            unresolved = set(self.mimic_map.keys())
            while unresolved:
                progressed = False
                for follower_idx in list(unresolved):
                    mimic_info = self.mimic_map[follower_idx]
                    parent_idx = mimic_info["parent_idx"]
                    parent_val = expanded[parent_idx]
                    if parent_val is None:
                        continue
                    expanded[follower_idx] = (
                        parent_val * mimic_info["multiplier"] + mimic_info["offset"]
                    )
                    unresolved.remove(follower_idx)
                    progressed = True

                if not progressed:
                    unresolved_names = [self.joint_names[idx] for idx in sorted(unresolved)]
                    self.node.get_logger().warn(
                        f"Failed to expand mimic command for joints {unresolved_names} on {self.namespace}."
                    )
                    return None

            return expanded

        def callback_pos(self, data):
            expanded = self.expand_command(data.data)
            if expanded is None:
                self.node.get_logger().warn("Pos callback invalid command")
                return
            self.cmd[0] = expanded
            self.cmd_stamp[0] = get_time_secs(self.node)
            self.has_received_cmd = True

        def callback_vel(self, data):
            expanded = self.expand_command(data.data)
            if expanded is None:
                self.node.get_logger().warn("Vel callback invalid command")
                return
            self.cmd[1] = expanded
            self.cmd_stamp[1] = get_time_secs(self.node)
            self.has_received_cmd = True

        def callback_eff(self, data):
            expanded = self.expand_command(data.data)
            if expanded is None:
                self.node.get_logger().warn("Eff callback invalid command")
                return
            self.cmd[2] = expanded
            self.cmd_stamp[2] = get_time_secs(self.node)
            self.has_received_cmd = True

        def get_joint_indices(self):
            return self.joint_indices

        def get_cmd(self):
            # Get the most recent control input
            now = get_time_secs(self.node)
            t_cmds = now - self.cmd_stamp
            t_cmd = t_cmds.min()
            idx = t_cmds.argmin()

            # Check if stored control command is recent enough. Otherwise do not send.
            if t_cmd < self.cmd_timeout:
                self.active_cmd_type = self.cmd_types[idx]
                return self.cmd[idx]

            return None

        def get_cmd_type(self):
            return self.active_cmd_type

    class BaseCommandSubscriber:
        """Base command subscriber (holonomic).

        Topic schema mirrors joint command topics for consistency:
          <ns>/<body>/base/joint_vel_cmd  (Float64MultiArray) with [vx, vy, wz]
        Units:
          vx, vy in m/s, wz in rad/s.
        """

        def __init__(self, node, namespace, body_id, cmd_timeout=0.1):
            self.node = node
            self.body_id = body_id
            self.namespace = namespace
            self.sub_vel = self.node.create_subscription(
                Float64MultiArray,
                namespace + "/joint_vel_cmd",
                self.callback_vel,
                qos_profile=rclpy.qos.qos_profile_system_default,
            )

            self.cmd_stamp = get_time_secs(self.node)
            self.cmd = None
            self.cmd_timeout = cmd_timeout

        def callback_vel(self, data: Float64MultiArray):
            if len(data.data) != 3:
                self.node.get_logger().warn(
                    f"Ignoring base joint_vel_cmd of length {len(data.data)} but expected 3 for body id {self.body_id}."
                )
                return
            self.cmd = list(data.data)
            self.cmd_stamp = get_time_secs(self.node)

        def get_cmd(self):
            if self.cmd is None:
                return None
            now = get_time_secs(self.node)
            if (now - self.cmd_stamp) < self.cmd_timeout:
                return self.cmd
            return None


def main(args=None):
    rclpy.init(args=args)
    sim = PhysicsSimulationROS()
    try:
        sim.run()
    finally:
        sim.sim.disconnect()
        sim.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

    # rclpy.init()
    # sim = PhysicsSimulationROS()
    ################################################################################################################
    # EXAMPLES OF LOADING ROBOTS AND OBJECTS, MOVING JOINTS AND SENDING JOINT COMMANDS
    ################################################################################################################
    # robot_id = sim.add_body(name="ur5e",
    #                         urdf="$SURROGATE_WS/ros1/src/surrogate-robotics-platform/ur5_custom_description/urdf/ur5e_custom_bullet.urdf",
    #                         position=(0, 0, 0), orientation=(0, 0, 0, 1),
    #                         joint_groups={"arm": (0, 1, 2, 3, 4, 5), "gripper": (6, 7, 8, 9, 10, 11, 12, 13, 14, 15)},
    #                         joint_values=[-1.57, -1.57, -1.57, -1.57, 1.57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    #                         static=True, agent=True)
    #
    # sim.set_body_joints(robot_id, [0, 1, 2, 3, 4], [-1.57, -1.57, -1.57, -1.57, 1.57])
    # sim.set_body_joints_control_command(robot_id, [0], [0.1], "joint_vel")
    #
    # robot_id2 = sim.add_body(name="ur5e_clon",
    #                          urdf="$SURROGATE_WS/ros1/src/surrogate-robotics-platform/ur5_custom_description/urdf/ur5e_custom_bullet.urdf",
    #                          position=(0, -2.5, 0), orientation=(0, 0, 0, 1),
    #                          joint_groups={"arm": (0, 1, 2, 3, 4, 5), "gripper": (6, 7, 8, 9, 10, 11, 12, 13, 14, 15)},
    #                          static=True, agent=True)
    # sim.set_body_joints(robot_id2, [0, 1, 2, 3, 4], [-1.57, -1.57, -1.57, -1.57, 1.57])
    # sim.set_body_joints_control_command(robot_id2, [0], [-0.1], "joint_vel")
    #
    # sim.add_body(name="apple_01",
    #              urdf="physics_sim/meshes/food/apple/apple.urdf",
    #              position=(0.5, 0, 0.3), orientation=(0, 0, 0, 1), static=False, agent=False)
    #
    # sim.add_body(name="plastic_box_01",
    #              urdf="physics_sim/meshes/plastic_box/plastic_box.urdf",
    #              position=(0.5, 0, 0.02), orientation=(0, 0, 0, 1), static=False, agent=False)
    #
    # sim.run()
    ################################################################################################################
    # EXAMPLES OF SENDING CONTROL COMMANDS THROUGH THE TOPIC INTERFACE
    ################################################################################################################
    # ros2 topic pub /physics_sim_ros/test_robot/arm/joint_pos_cmd std_msgs/msg/Float64MultiArray "{layout: {dim: [], data_offset: 0}, data: [0,0,0,0,1.57,0,0]}" -r 100
    # ros2 topic pub /physics_sim_ros/test_robot/arm/joint_vel_cmd std_msgs/msg/Float64MultiArray "{layout: {dim: [], data_offset: 0}, data: [0,0,0,0,1,0,0]}" -r 100
    # ros2 topic pub /physics_sim_ros/test_robot/arm/joint_eff_cmd std_msgs/msg/Float64MultiArray "{layout: {dim: [], data_offset: 0}, data: [0,0,0,0,0,0,0]}" -r 100
    ################################################################################################################

    ################################################################################################################
    # FORCE SET JOINT VALUES OF A BODY TO DESIRED VALUES
    ################################################################################################################
    # ros2 service call /physics_sim_ros/set_body_joints physics_sim_py/srv/SetBodyJoints "{body_id: 6, joint_indices: [0,1,2,3,4,5,6,7,8,9,10], joint_values: [0,0,0,0,0,-0.3,0.5,-0.5,-0.2,0.1,-0.2]}"
    ################################################################################################################

    ################################################################################################################
    # OLD EXAMPLES FOR THE ROS1 VERSION FOR LOADING ROBOTS AND OBJECTS, MOVING JOINTS AND SENDING JOINT COMMANDS
    # TROUGH SERVICES. TODO: INTERFACES ARE THE SAME, COMMANDS NEED TO BE ADAPTED FOR ROS2.
    ################################################################################################################
    # rosservice call /pybullet_sim/add_body "name: ur5
    # urdf_file: '$SURROGATE_WS/ros1/src/surrogate-robotics-platform/ur5_custom_description/urdf/ur5e_custom_bullet.urdf'
    # position: [-2, 0, 0]
    # orientation: [0,0,0,1]
    # joint_values: [-1.57, -1.57, -1.57, -1.57, 1.57, 0 ,0,0,0,0,0,0,0,0,0,0]
    # joint_groups:
    # - group_name: 'arm'
    #   joint_indices: [0,1,2,3,4,5]
    # - group_name: 'gripper'
    #   joint_indices: [6, 7, 8, 9, 10, 11, 12, 13, 14, 15]
    # fixed_base: false
    # agent: true"
    ################################################################################################################
    # rosservice call /pybullet_sim/remove_body "body_id: 0"
    ################################################################################################################
    # rosservice call /pybullet_sim/set_body_joints "body_id: 0
    # joint_indices: [0,1,2,3,4]
    # joint_values: [-1.57, -1.57, -1.57, -1.57, 1.57]"
    ################################################################################################################
