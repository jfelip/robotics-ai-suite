#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""
ROS2 node that syncs static simulation objects to differential IK collision services.

This node subscribes to the simulation state topic (physics_sim_interfaces/SimulationState)
and creates collision constraints on the configured IK nodes for fixed scene
objects. It is static-only: moving objects are ignored, and the colliders of an
object that leaves the simulation are removed.

Features:
- Creates collision constraints for explicitly static simulation objects/links
- Extracts fixed non-agent object names from a simulation scene config when provided
- Parses URDF files to extract the primitive collision geometry (box, sphere, cylinder);
  links without it are not obstacles, as they do not collide in the simulation either
- Optionally expresses collider poses in the frame of a link of a reference object (the
  base_frame of the IK)
- Re-registers the colliders when an IK node restarts

Usage:
    ros2 run physics_sim simulation_to_colliders_node.py \
        --ros-args \
        -p simulation_state_topic:=/physics_sim/simulation_state \
        -p target_services:="['/left_arm_peg', '/right_arm_peg']" \
        -p static_scene_config_file:=/path/to/scene.yaml
"""

import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, replace
from functools import partial
from typing import Callable, Dict, List, NamedTuple, Optional, Set, Tuple
from xml.etree import ElementTree as ET

import rclpy
from rclpy.client import Client
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from geometry_msgs.msg import Pose

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

from physics_sim_py.scene_config import load_scene_config
from physics_sim_interfaces.msg import SimulationLink, SimulationObject, SimulationState

from policy_execution_guardrails_msgs.srv import AddCollisionConstraint, RemoveCollisionConstraint

Vector3 = Tuple[float, float, float]
ZERO3: Vector3 = (0.0, 0.0, 0.0)

# (name, default, description); list defaults are declared as string arrays.
PARAMETERS = (
    ("simulation_state_topic", "/physics_sim/simulation_state",
     "Topic for simulation state messages"),
    ("target_services", [""],
     "IK node names; their ~/add_collision and ~/remove_collision services are used"),
    ("excluded_objects", [""], "List of object names to exclude from collision sync"),
    ("static_objects", [""],
     "List of simulation object names to register as static colliders"),
    ("static_scene_config_file", "",
     "Simulation scene YAML used to extract fixed non-agent object names"),
    ("default_collision_radius", 0.05,
     "Radius of the sphere that stands for each link of an object without a readable URDF"),
    ("service_timeout", 2.0, "Seconds before an unanswered add_collision request is re-sent"),
    ("reference_object", "",
     "Simulation object (the robot) that holds reference_link. Empty: collider poses are "
     "expressed in the simulation world frame"),
    ("reference_link", "",
     "Link of reference_object whose frame the collider poses are expressed in: the "
     "base_frame of the target IK nodes. Empty: the root link of the object URDF"),
)


@dataclass
class CollisionGeometry:
    """Collision geometry extracted from URDF or simulation."""

    name: str
    shape_type: str  # 'box', 'sphere' or 'cylinder', the shapes the IK accepts
    # Key of the link pose in TrackedObject.last_poses ("object/link")
    pose_key: str = ""
    # Shape-specific parameters
    half_extents: Optional[Vector3] = None  # box
    radius: Optional[float] = None  # sphere/cylinder
    length: Optional[float] = None  # cylinder
    # Offset from link frame
    origin_xyz: Tuple[float, ...] = ZERO3
    origin_rpy: Tuple[float, ...] = ZERO3


@dataclass
class TrackedObject:
    """Tracking information for a static simulation object."""

    # Shape name -> geometry; a link with several collision shapes yields "object/link_<i>"
    # names, a link with one shape "object/link".
    links: Dict[str, CollisionGeometry] = field(default_factory=dict)
    # "object/link" -> link pose (in the reference frame) used for registration
    last_poses: Dict[str, Pose] = field(default_factory=dict)
    is_registered: bool = False
    urdf_path: Optional[str] = None
    urdf_parsed: bool = False  # True once the URDF was read
    # Link name -> URDF primitive collisions; None when the object has no readable URDF.
    urdf_collisions: Optional[Dict[str, List[CollisionGeometry]]] = None


class ServiceClients(NamedTuple):
    """Collision service clients of one IK node."""

    add: Client
    remove: Client


def _floats(text: str) -> Tuple[float, ...]:
    return tuple(float(x) for x in text.split())


def _is_truthy(value) -> bool:
    """Return True for YAML/launch-style boolean truthy values."""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


def _is_fixed_scenery(body) -> bool:
    """Return whether a scene config body is a named, fixed, non-agent object."""
    if not isinstance(body, dict):
        return False
    name = body.get("name", "")
    return (
        _is_truthy(body.get("fixed", False))
        and not _is_truthy(body.get("agent", False))
        and isinstance(name, str)
        and bool(name)
    )


def _parse_box(elem: ET.Element) -> dict:
    size = _floats(elem.get("size", "0.1 0.1 0.1"))
    return {"shape_type": "box", "half_extents": (size[0] / 2, size[1] / 2, size[2] / 2)}


def _parse_sphere(elem: ET.Element) -> dict:
    return {"shape_type": "sphere", "radius": float(elem.get("radius", "0.05"))}


def _parse_cylinder(elem: ET.Element) -> dict:
    return {
        "shape_type": "cylinder",
        "radius": float(elem.get("radius", "0.05")),
        "length": float(elem.get("length", "0.1")),
    }


# URDF <geometry> children in lookup order; the first one present defines the shape.
# The IK accepts only primitives, so mesh collisions are not used.
SHAPE_PARSERS: Tuple[Tuple[str, Callable[[ET.Element], dict]], ...] = (
    ("box", _parse_box),
    ("sphere", _parse_sphere),
    ("cylinder", _parse_cylinder),
)

# Shape-specific fields of an add_collision constraint.
SHAPE_FIELDS: Dict[str, Callable[[CollisionGeometry], dict]] = {
    "sphere": lambda geom: {"radius": geom.radius},
    "box": lambda geom: {"half_extents": list(geom.half_extents)},
    "cylinder": lambda geom: {"radius": geom.radius, "length": geom.length},
}


def _describe_shape(geom: CollisionGeometry) -> str:
    """Return a short human-readable description of a collision shape."""
    details = ""
    if geom.shape_type == "box" and geom.half_extents:
        details = f" (half_extents={geom.half_extents})"
    elif geom.shape_type == "sphere" and geom.radius:
        details = f" (r={geom.radius:.3f})"
    elif geom.shape_type == "cylinder" and geom.radius and geom.length:
        details = f" (r={geom.radius:.3f}, l={geom.length:.3f})"
    return f"{geom.shape_type}{details}"


def _urdf_root_link(urdf_path: str) -> Optional[str]:
    """Return the root link name of a URDF file, or None if it cannot be read."""
    try:
        robot = ET.parse(urdf_path).getroot()  # nosec B314: local model file
    except (OSError, ET.ParseError, TypeError):
        return None
    children = {child.get("link") for child in robot.iter("child")}
    return next(
        (link.get("name") for link in robot.findall("link") if link.get("name") not in children),
        None,
    )


def _pose_in_frame(pose: Pose, frame: Pose) -> Pose:
    """Return ``pose`` (world) expressed in ``frame`` (world): frame^-1 * pose."""
    fq = frame.orientation
    # Inverse rotation of the frame quaternion (conjugate of a unit quaternion).
    ix, iy, iz, iw = -fq.x, -fq.y, -fq.z, fq.w

    def qmul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )

    d = (
        pose.position.x - frame.position.x,
        pose.position.y - frame.position.y,
        pose.position.z - frame.position.z,
        0.0,
    )
    rotated = qmul(qmul((ix, iy, iz, iw), d), (fq.x, fq.y, fq.z, fq.w))
    po = pose.orientation
    rel_q = qmul((ix, iy, iz, iw), (po.x, po.y, po.z, po.w))
    out = Pose()
    out.position.x, out.position.y, out.position.z = rotated[0], rotated[1], rotated[2]
    out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = rel_q
    return out


def _apply_collision_origin(
    link_pos: List[float],
    link_quat: List[float],
    origin_xyz: Tuple[float, ...],
    origin_rpy: Tuple[float, ...],
) -> Tuple[List[float], List[float]]:
    """Return the collision shape pose ``link_pose * origin`` as (position, quaternion)."""
    # Quaternion from RPY (ZYX convention)
    roll, pitch, yaw = origin_rpy
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    qx2 = sr * cp * cy - cr * sp * sy
    qy2 = cr * sp * cy + sr * cp * sy
    qz2 = cr * cp * sy - sr * sp * cy
    qw2 = cr * cp * cy + sr * sp * sy

    qx, qy, qz, qw = link_quat
    result_quat = [
        qw * qx2 + qx * qw2 + qy * qz2 - qz * qy2,
        qw * qy2 - qx * qz2 + qy * qw2 + qz * qx2,
        qw * qz2 + qx * qy2 - qy * qx2 + qz * qw2,
        qw * qw2 - qx * qx2 - qy * qy2 - qz * qz2,
    ]

    # Rotate the origin offset by the link orientation and add it to the link position.
    ox, oy, oz = origin_xyz
    r00 = 1 - 2 * (qy * qy + qz * qz)
    r01 = 2 * (qx * qy - qz * qw)
    r02 = 2 * (qx * qz + qy * qw)
    r10 = 2 * (qx * qy + qz * qw)
    r11 = 1 - 2 * (qx * qx + qz * qz)
    r12 = 2 * (qy * qz - qx * qw)
    r20 = 2 * (qx * qz - qy * qw)
    r21 = 2 * (qy * qz + qx * qw)
    r22 = 1 - 2 * (qx * qx + qy * qy)
    result_pos = [
        link_pos[0] + (r00 * ox + r01 * oy + r02 * oz),
        link_pos[1] + (r10 * ox + r11 * oy + r12 * oz),
        link_pos[2] + (r20 * ox + r21 * oy + r22 * oz),
    ]
    return result_pos, result_quat


class URDFCollisionParser:
    """Parser for extracting collision geometries from URDF files."""

    def __init__(self, logger):
        self._cache: Dict[str, Dict[str, List[CollisionGeometry]]] = {}
        self._logger = logger

    def resolve_urdf_path(self, urdf_path: str) -> Optional[str]:
        """Resolve an absolute, file:// or package:// URDF path; None if not found."""
        if not urdf_path:
            return None

        if urdf_path.startswith("package://"):
            return self._resolve_package_uri(urdf_path)

        if urdf_path.startswith("file://"):
            urdf_path = urdf_path[len("file://") :]

        if os.path.isabs(urdf_path) and os.path.exists(urdf_path):
            return urdf_path

        self._logger.warning(f"Cannot resolve URDF path: {urdf_path}")
        return None

    def _resolve_package_uri(self, uri: str) -> Optional[str]:
        package_name, separator, relative_path = uri[len("package://") :].partition("/")
        if not separator:
            self._logger.warning(f"Invalid package URI: {uri}")
            return None
        try:
            package_share = get_package_share_directory(package_name)
        except PackageNotFoundError:
            self._logger.warning(f"Package not found: {package_name}")
            return None
        resolved = os.path.join(package_share, relative_path)
        if os.path.exists(resolved):
            return resolved
        self._logger.warning(f"URDF file not found: {resolved}")
        return None

    def parse_urdf(self, urdf_path: str) -> Optional[Dict[str, List[CollisionGeometry]]]:
        """
        Parse a URDF file and extract the primitive collision geometries of each link.

        Args:
            urdf_path: Path to URDF file (can be package:// URI)

        Returns:
            Dictionary mapping link_name -> list of CollisionGeometry, without the links
            that have none, or None when the URDF cannot be read
        """
        if urdf_path in self._cache:
            return self._cache[urdf_path]

        resolved_path = self.resolve_urdf_path(urdf_path)
        if not resolved_path:
            self._logger.warning(f"Could not resolve URDF: {urdf_path}")
            return None

        root = self._read_urdf(resolved_path)
        if root is None:
            return None

        result: Dict[str, List[CollisionGeometry]] = {}
        for link_elem in root.findall(".//link"):
            link_name = link_elem.get("name")
            geoms = self._parse_link_collisions(link_elem, link_name) if link_name else []
            if geoms:
                result[link_name] = geoms
                self._logger.debug(f"  Link '{link_name}': {len(geoms)} collision geometries")

        self._cache[urdf_path] = result
        self._logger.info(f"Parsed URDF: {resolved_path} ({len(result)} links with collision)")
        return result

    def _read_urdf(self, resolved_path: str) -> Optional[ET.Element]:
        try:
            return ET.parse(resolved_path).getroot()  # nosec B314: local model file
        except ET.ParseError as e:
            self._logger.warning(f"Failed to parse URDF {resolved_path}: {e}")
        except Exception as e:
            self._logger.warning(f"Failed to read URDF {resolved_path}: {e}")
        return None

    def _parse_link_collisions(
        self, link_elem: ET.Element, link_name: str
    ) -> List[CollisionGeometry]:
        geoms = (
            self._parse_collision_element(collision_elem, link_name)
            for collision_elem in link_elem.findall("collision")
        )
        return [geom for geom in geoms if geom is not None]

    @staticmethod
    def _parse_origin(origin_elem: Optional[ET.Element]) -> Tuple[tuple, tuple]:
        origin_xyz = ZERO3
        origin_rpy = ZERO3
        if origin_elem is not None:
            try:
                origin_xyz = _floats(origin_elem.get("xyz", "0 0 0"))
                origin_rpy = _floats(origin_elem.get("rpy", "0 0 0"))
            except ValueError:
                pass
        return origin_xyz, origin_rpy

    def _parse_collision_element(
        self, collision_elem: ET.Element, link_name: str
    ) -> Optional[CollisionGeometry]:
        """Parse a <collision> element; None if its geometry is missing or invalid."""
        origin_xyz, origin_rpy = self._parse_origin(collision_elem.find("origin"))

        geometry_elem = collision_elem.find("geometry")
        if geometry_elem is None:
            return None

        for tag, parse_shape in SHAPE_PARSERS:
            shape_elem = geometry_elem.find(tag)
            if shape_elem is None:
                continue
            try:
                shape = parse_shape(shape_elem)
            except (ValueError, IndexError):
                return None
            return CollisionGeometry(
                name=link_name, origin_xyz=origin_xyz, origin_rpy=origin_rpy, **shape
            )
        return None


class SimulationToCollidersNode(Node):
    """
    Node that synchronizes static simulation objects to IK collision constraints.

    Subscribes to simulation state and forwards collision information to
    registered differential IK nodes via their collision services.
    """

    def __init__(self):
        super().__init__("simulation_to_colliders")

        self._declare_parameters()
        self._get_parameters()

        # State tracking
        self._tracked_objects: Dict[str, TrackedObject] = {}
        self._registered_constraints: Dict[str, Set[str]] = {}  # service -> constraint names
        # (service, constraint name) -> send time of the unanswered request
        self._pending_add_requests: Dict[Tuple[str, str], float] = {}
        self._pending_remove_requests: Dict[Tuple[str, str], float] = {}
        self._ignored_dynamic_objects: Set[str] = set()
        self._lock = threading.Lock()

        self._urdf_parser = URDFCollisionParser(self.get_logger())

        # Service clients (created lazily) and per-service availability
        self._service_clients: Dict[str, ServiceClients] = {}
        self._services_ready: Dict[str, bool] = {}
        self._services_warned: Set[str] = set()
        self._service_callback_group = ReentrantCallbackGroup()

        self._sim_state_sub = self.create_subscription(
            SimulationState, self.simulation_state_topic, self._simulation_state_callback, 10
        )
        self.get_logger().debug(f"Subscribed to: {self.simulation_state_topic}")

        timer_group = ReentrantCallbackGroup()
        self._status_timer = self.create_timer(
            5.0, self._status_timer_callback, callback_group=timer_group
        )
        self._registration_retry_timer = self.create_timer(
            1.0, self._registration_retry_timer_callback, callback_group=timer_group
        )

        self._log_config()
        self.get_logger().debug("Simulation to colliders node initialized")

    def _declare_parameters(self):
        """Declare ROS2 parameters."""
        for name, default, description in PARAMETERS:
            descriptor = ParameterDescriptor(description=description)
            if isinstance(default, list):
                descriptor.type = ParameterType.PARAMETER_STRING_ARRAY
            self.declare_parameter(name, default, descriptor)

    def _param(self, name: str):
        return self.get_parameter(name).value

    def _get_parameters(self):
        """Get parameter values."""
        self.simulation_state_topic: str = self._param("simulation_state_topic")
        self.target_services = [
            s.rstrip("/") for s in self._param("target_services") if s.rstrip("/")
        ]
        self.excluded_objects = {s for s in self._param("excluded_objects") if s}
        self.static_objects = {s for s in self._param("static_objects") if s}
        self.static_scene_config_file: str = self._param("static_scene_config_file")
        self.static_objects.update(
            self._load_static_objects_from_scene(self.static_scene_config_file)
        )
        self.default_collision_radius: float = self._param("default_collision_radius")
        self.service_timeout: float = self._param("service_timeout")
        self.reference_object: str = self._param("reference_object")
        self._reference_root_link: Optional[str] = self._param("reference_link") or None

    def _log_config(self):
        """Log current configuration."""
        log = self.get_logger()
        log.debug("Configuration:")
        log.debug(f"  Simulation topic: {self.simulation_state_topic}")
        log.debug(f"  Target services: {self.target_services}")
        log.debug(f"  Excluded objects: {self.excluded_objects}")
        log.debug(f"  Static objects: {self.static_objects}")
        log.debug(f"  Static scene config: {self.static_scene_config_file or 'none'}")

    def _load_static_objects_from_scene(self, scene_config_file: str) -> Set[str]:
        """Load fixed non-agent body names from a simulation scene YAML file."""
        if not scene_config_file:
            return set()

        if not os.path.exists(scene_config_file):
            self.get_logger().warning(f"Static scene config does not exist: {scene_config_file}")
            return set()

        try:
            scene_config = load_scene_config(scene_config_file)
        except Exception as error:
            self.get_logger().warning(
                f"Failed to read static scene config {scene_config_file}: {error}"
            )
            return set()

        static_objects = {
            body["name"]
            for body in scene_config.get("bodies", []) or []
            if _is_fixed_scenery(body)
        }
        if static_objects:
            self.get_logger().info(
                f"Loaded {len(static_objects)} static collider objects from {scene_config_file}: "
                f"{sorted(static_objects)}"
            )
        return static_objects

    def _is_static_object(self, sim_obj: SimulationObject) -> bool:
        """Return whether a simulation object should become a static collider."""
        return sim_obj.name in self.static_objects

    def _clear_service_registrations(self, service_base: str):
        """Drop cached registrations for one service and trigger re-registration."""
        registered = self._registered_constraints.setdefault(service_base, set())
        cleared = len(registered)
        registered.clear()

        for pending in (self._pending_add_requests, self._pending_remove_requests):
            for pending_key in [key for key in pending if key[0] == service_base]:
                del pending[pending_key]

        for tracked in self._tracked_objects.values():
            if tracked.links:
                tracked.is_registered = False

        if cleared > 0:
            self.get_logger().warning(
                f"Cleared {cleared} cached constraints for {service_base}; "
                "static colliders will be re-registered"
            )

    def _reconcile_service_states(self):
        """Detect service disappear/reappear events and recover registrations."""
        for service_base in self.target_services:
            clients = self._get_service_clients(service_base)
            currently_ready = all(client.service_is_ready() for client in clients)
            previously_ready = self._services_ready.get(service_base, False)
            if currently_ready:
                self._on_services_available(service_base, previously_ready)
            else:
                self._on_services_unavailable(service_base, previously_ready)

    def _on_services_unavailable(self, service_base: str, previously_ready: bool):
        if previously_ready:
            self._services_ready[service_base] = False
            self._services_warned.add(service_base)
            self.get_logger().warning(
                f"Services for {service_base} became unavailable; "
                "will restore static colliders once it returns"
            )
            self._clear_service_registrations(service_base)
        elif service_base not in self._services_warned:
            self._services_warned.add(service_base)
            self.get_logger().warning(
                f"Waiting for services for {service_base} (IK node may not be running yet)"
            )

    def _on_services_available(self, service_base: str, previously_ready: bool):
        self._services_ready[service_base] = True

        if service_base in self._services_warned:
            self._services_warned.discard(service_base)
            self.get_logger().info(f"Services for {service_base} are available")

        # If it was previously down and we had cached constraints, assume
        # server-side state was lost and force full re-registration.
        if not previously_ready and self._registered_constraints.get(service_base):
            self.get_logger().warning(
                f"Services for {service_base} recovered; re-registering static colliders"
            )
            self._clear_service_registrations(service_base)

    def _get_service_clients(self, service_base: str) -> ServiceClients:
        """Get or create the collision service clients of an IK node (e.g. '/left_arm_peg')."""
        clients = self._service_clients.get(service_base)
        if clients is None:
            group = self._service_callback_group
            clients = ServiceClients(
                add=self.create_client(
                    AddCollisionConstraint, f"{service_base}/add_collision", callback_group=group
                ),
                remove=self.create_client(
                    RemoveCollisionConstraint,
                    f"{service_base}/remove_collision",
                    callback_group=group,
                ),
            )
            self._service_clients[service_base] = clients
            self._registered_constraints.setdefault(service_base, set())
            self._services_ready[service_base] = False
            self.get_logger().debug(f"Created service clients for {service_base}")
        return clients

    def _services_available(self, service_base: str) -> bool:
        """Return (without blocking) whether all collision services of an IK node are ready."""
        if self._services_ready.get(service_base, False):
            return True

        clients = self._get_service_clients(service_base)
        if not clients.add.service_is_ready():
            if service_base not in self._services_warned:
                self.get_logger().warning(
                    f"Waiting for service {service_base}/add_collision... "
                    f"(IK node may not be running yet)"
                )
                self._services_warned.add(service_base)
            return False

        if not clients.remove.service_is_ready():
            return False

        self._services_ready[service_base] = True
        self._services_warned.discard(service_base)
        self.get_logger().debug(f"All services ready for {service_base}")
        return True

    def _simulation_state_callback(self, msg: SimulationState):
        """
        Process simulation state message.

        Creates collision constraints for static simulation objects only and removes
        the constraints of objects that left the simulation.
        """
        with self._lock:
            reference_pose = None
            if self.reference_object:
                reference_pose = self._reference_pose(msg)
                if reference_pose is None:
                    return

            for sim_obj in msg.objects:
                if sim_obj.name not in self.excluded_objects:
                    self._sync_object(sim_obj, reference_pose)

            current_objects = {sim_obj.name for sim_obj in msg.objects}
            for obj_name in set(self._tracked_objects.keys()) - current_objects:
                self._remove_object_constraints(obj_name, self._tracked_objects.pop(obj_name))

    def _reference_pose(self, msg: SimulationState) -> Optional[Pose]:
        """Return the world pose of the reference link, None if it is not present."""
        reference = next(
            (obj for obj in msg.objects if obj.name == self.reference_object and obj.links),
            None,
        )
        if reference is None:
            return None
        if self._reference_root_link is None:
            self._reference_root_link = _urdf_root_link(reference.urdf_path) or ""
        root = next(
            (link for link in reference.links if link.name == self._reference_root_link),
            None,
        )
        if root is None:
            self.get_logger().warning(
                f"Reference link '{self._reference_root_link}' of '{self.reference_object}' "
                "is not in the simulation state; links without a visual are not published",
                throttle_duration_sec=10.0,
            )
            return None
        return root.pose

    def _sync_object(self, sim_obj: SimulationObject, reference_pose: Optional[Pose]):
        """Track a static object and register its colliders until all of them are accepted."""
        obj_name = sim_obj.name
        if not self._is_static_object(sim_obj):
            if obj_name not in self._ignored_dynamic_objects:
                self._ignored_dynamic_objects.add(obj_name)
                self.get_logger().debug(f"Ignoring non-static simulation object: {obj_name}")
            return

        tracked = self._tracked_objects.get(obj_name)
        if tracked is None:
            tracked = TrackedObject(urdf_path=sim_obj.urdf_path or None)
            self._tracked_objects[obj_name] = tracked
            self.get_logger().debug(
                f"New simulation object detected: {obj_name} "
                f"(URDF: {tracked.urdf_path or 'none'})"
            )

        if tracked.is_registered:
            return

        urdf_collisions = self._object_urdf_collisions(obj_name, tracked, sim_obj.urdf_path)
        for link in sim_obj.links:
            self._sync_link(tracked, f"{obj_name}/{link.name}", link, urdf_collisions,
                            reference_pose)

        if tracked.links:
            tracked.is_registered = self._register_object_constraints(tracked)

    def _object_urdf_collisions(
        self, obj_name: str, tracked: TrackedObject, urdf_path: str
    ) -> Optional[Dict[str, List[CollisionGeometry]]]:
        """Return the URDF collision geometry of the object, None without a readable URDF."""
        if not tracked.urdf_path and urdf_path:
            tracked.urdf_path = urdf_path
            tracked.urdf_parsed = False
            self.get_logger().debug(f"URDF path available for {obj_name}: {urdf_path}")

        if tracked.urdf_path and not tracked.urdf_parsed:
            tracked.urdf_collisions = self._urdf_parser.parse_urdf(tracked.urdf_path)
            tracked.urdf_parsed = True
            if tracked.urdf_collisions is not None:
                self.get_logger().debug(
                    f"Parsed collision geometry for {obj_name}: "
                    f"{sum(len(v) for v in tracked.urdf_collisions.values())} shapes in "
                    f"{len(tracked.urdf_collisions)} links"
                )
        return tracked.urdf_collisions

    def _sync_link(
        self,
        tracked: TrackedObject,
        base_full_name: str,
        link: SimulationLink,
        urdf_collisions: Optional[Dict[str, List[CollisionGeometry]]],
        reference_pose: Optional[Pose],
    ):
        """Create the collision shapes of a link once and store its latest pose."""
        if not any(name.startswith(base_full_name) for name in tracked.links):
            for geom in self._link_collisions(urdf_collisions, link, base_full_name):
                tracked.links[geom.name] = geom

        # Shapes apply their collision origin offset to this pose when registered.
        tracked.last_poses[base_full_name] = (
            link.pose if reference_pose is None else _pose_in_frame(link.pose, reference_pose)
        )

    def _link_collisions(
        self,
        urdf_collisions: Optional[Dict[str, List[CollisionGeometry]]],
        link: SimulationLink,
        base_full_name: str,
    ) -> List[CollisionGeometry]:
        """Return the link's URDF primitive collisions.

        A link without them does not collide in the simulation either (or has mesh
        collisions only, which the IK does not accept), so it yields no shape. An object
        without a readable URDF gets a sphere of default_collision_radius per link.
        """
        if urdf_collisions is None:
            return [CollisionGeometry(name=base_full_name, shape_type="sphere",
                                      pose_key=base_full_name,
                                      radius=self.default_collision_radius)]
        geoms = urdf_collisions.get(link.name)
        if not geoms:
            return []

        result = []
        for idx, geom in enumerate(geoms):
            full_name = base_full_name if len(geoms) == 1 else f"{base_full_name}_{idx}"
            shape = replace(geom, name=full_name, pose_key=base_full_name)
            result.append(shape)
            self.get_logger().debug(
                f"Using URDF collision for {full_name}: {shape.shape_type} "
                f"(half_extents={shape.half_extents}, radius={shape.radius})"
            )
        return result

    def _register_object_constraints(self, tracked: TrackedObject) -> bool:
        """
        Send add_collision requests for the object's unregistered shapes to all targets.

        Returns:
            True only when every target service has every expected constraint.
        """
        now = time.monotonic()
        for service_base in self.target_services:
            if self._services_available(service_base):
                self._send_add_requests(service_base, tracked, now)
            else:
                self.get_logger().debug(
                    f"Services for {service_base} not ready, skipping registration"
                )
        return self._object_fully_registered(tracked)

    def _send_add_requests(self, service_base: str, tracked: TrackedObject, now: float):
        add_client = self._get_service_clients(service_base).add
        registered = self._registered_constraints.get(service_base, set())
        for full_name, geom in tracked.links.items():
            if full_name in registered or self._add_request_pending(service_base, full_name, now):
                continue

            request = AddCollisionConstraint.Request()
            constraint = self._build_constraint_json(
                full_name, geom, tracked.last_poses[geom.pose_key]
            )
            # A removal still pending from an earlier appearance must not be re-sent.
            self._pending_remove_requests.pop((service_base, full_name), None)
            try:
                request.json_data = json.dumps(constraint)
                future = add_client.call_async(request)
                self._pending_add_requests[(service_base, full_name)] = now
                future.add_done_callback(
                    partial(self._handle_add_collision_response, service_base, full_name)
                )
            except Exception as e:
                self._pending_add_requests.pop((service_base, full_name), None)
                self.get_logger().warning(f"Failed to register {full_name}: {e}")

    def _add_request_pending(self, service_base: str, full_name: str, now: float) -> bool:
        """Return whether an add request is in flight; forget it once it timed out."""
        pending_since = self._pending_add_requests.get((service_base, full_name))
        if pending_since is None:
            return False
        if now - pending_since < self.service_timeout:
            return True
        self.get_logger().debug(
            f"Retrying timed out add_collision request: {full_name} -> {service_base}"
        )
        del self._pending_add_requests[(service_base, full_name)]
        return False

    def _handle_add_collision_response(self, service_base: str, full_name: str, future):
        """Record the result of an asynchronous add_collision request."""
        with self._lock:
            if self._pending_add_requests.pop((service_base, full_name), None) is None:
                # Superseded: the object left the simulation or the service was reset.
                return

            try:
                result = future.result()
            except Exception as exc:
                self.get_logger().warning(
                    f"add_collision request failed: {full_name} -> {service_base}: {exc}"
                )
                return

            if result is None:
                self.get_logger().warning(
                    f"add_collision request returned no response: {full_name} -> {service_base}"
                )
                return

            if result.success:
                self._registered_constraints.setdefault(service_base, set()).add(full_name)
                self.get_logger().debug(f"Registered constraint: {full_name} -> {service_base}")
                return

            self.get_logger().debug(
                f"Constraint rejected: {full_name} -> {service_base}: {result.message}"
            )

    def _object_fully_registered(self, tracked: TrackedObject) -> bool:
        """Return whether all collision shapes are registered in all targets."""
        expected_constraints = set(tracked.links.keys())
        if not expected_constraints or not self.target_services:
            return False

        return all(
            expected_constraints.issubset(self._registered_constraints.get(service_base, set()))
            for service_base in self.target_services
        )

    def _build_constraint_json(self, name: str, geom: CollisionGeometry, pose: Pose) -> dict:
        """Build JSON constraint definition with collision origin offset applied."""
        position = [pose.position.x, pose.position.y, pose.position.z]
        orientation = [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        ]
        if geom.origin_xyz != ZERO3 or geom.origin_rpy != ZERO3:
            position, orientation = _apply_collision_origin(
                position, orientation, geom.origin_xyz, geom.origin_rpy
            )

        constraint = {
            "name": name,
            "type": geom.shape_type,
            "position": position,
            "orientation": orientation,
            "active": True,
        }
        constraint.update(SHAPE_FIELDS[geom.shape_type](geom))
        return constraint

    def _registration_retry_timer_callback(self):
        """Retry pending registrations and removals without blocking subscribers."""
        with self._lock:
            self._reconcile_service_states()
            for tracked in self._tracked_objects.values():
                if not tracked.is_registered and tracked.links:
                    tracked.is_registered = self._register_object_constraints(tracked)
            self._retry_remove_requests()

    def _status_timer_callback(self):
        """Periodic callback to log status of managed colliders."""
        with self._lock:
            total_objects = len(self._tracked_objects)
            total_constraints = sum(
                len(constraints) for constraints in self._registered_constraints.values()
            )

            if total_objects == 0 and total_constraints == 0:
                self.get_logger().debug(
                    "[Status] No colliders managed. Waiting for simulation state..."
                )
                return

            status_lines = [
                f"[Status] Managing {total_objects} static objects, "
                f"{total_constraints} total constraints"
            ]
            for obj_name, tracked in self._tracked_objects.items():
                registered_str = "registered" if tracked.is_registered else "pending"
                urdf_str = f"URDF: {tracked.urdf_path}" if tracked.urdf_path else "no URDF"
                status_lines.append(
                    f"  - {obj_name}: {len(tracked.links)} shapes ({registered_str}, {urdf_str})"
                )
                status_lines.extend(
                    f"      {full_name}: {_describe_shape(geom)}"
                    for full_name, geom in tracked.links.items()
                )
            status_lines.extend(
                f"  Service {service_base}: {len(constraints)} constraints"
                for service_base, constraints in self._registered_constraints.items()
                if constraints
            )
            self.get_logger().debug("\n".join(status_lines))

    def _remove_object_constraints(self, obj_name: str, tracked: TrackedObject):
        """Remove all constraints for an object (including in-flight adds) from all services."""
        now = time.monotonic()
        for service_base in self.target_services:
            if not self._services_ready.get(service_base, False):
                continue

            if not self._get_service_clients(service_base).remove.service_is_ready():
                # Service went down, mark as not ready
                self._services_ready[service_base] = False
                continue

            registered = self._registered_constraints[service_base]
            for full_name in tracked.links.keys():
                in_flight = self._pending_add_requests.pop((service_base, full_name), None)
                if full_name in registered or in_flight is not None:
                    registered.discard(full_name)
                    self._send_remove_request(service_base, full_name, now)

        self.get_logger().debug(f"Removed object: {obj_name}")

    def _send_remove_request(self, service_base: str, full_name: str, now: float):
        """Send a remove_collision request; it is re-sent while unanswered."""
        request = RemoveCollisionConstraint.Request()
        request.name = full_name
        self._pending_remove_requests[(service_base, full_name)] = now
        try:
            future = self._get_service_clients(service_base).remove.call_async(request)
        except Exception as e:
            self.get_logger().warning(f"Failed to remove {full_name}: {e}")
            return
        future.add_done_callback(
            partial(self._handle_remove_collision_response, service_base, full_name)
        )

    def _retry_remove_requests(self):
        """Re-send remove requests unanswered for service_timeout (e.g. dropped in a burst)."""
        now = time.monotonic()
        for (service_base, full_name), sent in list(self._pending_remove_requests.items()):
            if now - sent < self.service_timeout or not self._services_ready.get(service_base):
                continue
            self.get_logger().debug(
                f"Retrying timed out remove_collision request: {full_name} -> {service_base}"
            )
            self._send_remove_request(service_base, full_name, now)

    def _handle_remove_collision_response(self, service_base: str, full_name: str, future):
        """Record the result of an asynchronous remove_collision request."""
        with self._lock:
            self._pending_remove_requests.pop((service_base, full_name), None)
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().warning(
                f"remove_collision request failed: {full_name} -> {service_base}: {exc}"
            )
            return
        if result is not None and result.success:
            self.get_logger().debug(f"Removed constraint: {full_name} -> {service_base}")
        else:
            self.get_logger().debug(
                f"Constraint removal rejected: {full_name} -> {service_base}: "
                f"{result.message if result is not None else 'no response'}"
            )


def main(args=None):
    rclpy.init(args=args)

    node = SimulationToCollidersNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    try:
        node.get_logger().debug("Simulation to colliders node running...")
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        # The SIGINT handler may already have shut the context down.
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
