#!/usr/bin/env python3
# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""ROS node that runs catalog-backed pick, place, home, release and clean-up operations."""

import threading
from collections import Counter
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from semantic_vision_msgs.msg import MultiviewObjectTrackArray
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from object_manipulation_primitives.catalog.catalog import Catalog, package_config_root
from object_manipulation_primitives.catalog.models import Pose
from object_manipulation_primitives.clock import ros_time_source
from object_manipulation_primitives.coordinator.force_feedback import (
    ForceFeedback,
    ForceFeedbackSettings,
)
from object_manipulation_primitives.coordinator.grasp_ranking import GraspRanking
from object_manipulation_primitives.coordinator.parameters import (
    CoordinatorParameters,
    declare_runtime_parameters,
)
from object_manipulation_primitives.coordinator.perception import (
    DetectedObjects,
    Detection,
    catalog_object_id,
    parse_tracks,
    track_sort_key,
)
from object_manipulation_primitives.coordinator.placement_areas import (
    PlacementArea,
    load_placement_areas,
)
from object_manipulation_primitives.coordinator.scene_markers import (
    SceneMarkerPublisher,
    area_markers,
    detection_markers,
)
from object_manipulation_primitives.execution.action_chunk_controller import (
    ActionChunkMotionController,
)
from object_manipulation_primitives.execution.interfaces import (
    ControlStatus,
    HeldObjectContext,
    PrimitiveResult,
    PrimitiveState,
)
from object_manipulation_primitives.execution.pick import PickPrimitive
from object_manipulation_primitives.execution.place import PlacePrimitive

ACTIVE_STATES = frozenset(('PICKING', 'PLACING', 'HOMING', 'RELEASING'))
FINISHED = (PrimitiveState.FAILED, PrimitiveState.CANCELLED)
GRIPPER_FAILURES = frozenset(('gripper_rejected', 'grasp_failed'))
RELEASE_FAILURES = frozenset(('release_rejected', 'release_failed'))
MARKER_PARAMETERS = frozenset(('requested_object_id', 'display_grasp_count', 'robot_reach_xy_m'))
LATCHED = QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def _reply(response, success: bool, message: str):
    response.success = success
    response.message = message
    return response


class ManipulationCoordinator(Node):
    """Run pick and place on detected catalog objects through the action-chunk executor.

    Services (``std_srvs/Trigger``): ``~/pick`` the ``requested_object_id``,
    ``~/place`` it on ``requested_placement_area``, ``~/home``, ``~/release``,
    ``~/cleanup`` (sort every detected object to its area) and ``~/cancel``.
    The state is reported through the ``operation_state`` and ``status_message``
    parameters: ``IDLE``, ``PICKING``, ``HELD``, ``PLACING``, ``HOMING`` or
    ``RELEASING``.
    """

    def __init__(self, **kwargs) -> None:
        """Load the catalog and the placement areas and create the ROS interfaces."""
        super().__init__('manipulation_coordinator', **kwargs)
        self._now = ros_time_source(self)
        self._params = CoordinatorParameters.declare(self)
        declare_runtime_parameters(self)
        params = self._params
        self._catalog = Catalog.load(Path(params.catalog_path) if params.catalog_path else None)
        self._areas = load_placement_areas(
            Path(params.placement_areas_config) if params.placement_areas_config
            else package_config_root() / 'placement_areas.yaml')
        self._publish_catalog_parameters()
        self.add_on_set_parameters_callback(self._parameters_callback)
        self._arm: ActionChunkMotionController | None = None
        self._pick: PickPrimitive | None = None
        self._place: PlacePrimitive | None = None
        self._active_primitive: PickPrimitive | PlacePrimitive | None = None
        self._held_object: HeldObjectContext | None = None
        self._operation_state = 'IDLE'
        self._status_message = 'Ready'
        self._action_started_at: float | None = None
        self._selected_grasp_id = ''
        self._home_active = False
        self._home_return_state = 'IDLE'
        self._release_active = False
        self._cleanup_active = False
        self._cleanup_area = ''
        self._cleanup_retries = 0
        self._cleanup_generation = 0
        self._cleanup_waiting = False
        self._diff_ik_active = False
        self._velocity_shaping_active = False
        self._ik_esdf_enabled: bool | None = None
        self._gripper_pose: Pose | None = None
        self._detections = DetectedObjects(params.detection_timeout_sec)
        self._start_tf_listener()
        self._force = self._create_force_feedback()
        self._create_interfaces()
        self._publish_state()
        self.add_post_set_parameters_callback(self._parameters_changed)

    def _publish_catalog_parameters(self) -> None:
        self.set_parameters([
            Parameter('catalog_object_ids', Parameter.Type.STRING_ARRAY,
                      sorted(self._catalog.objects)),
            Parameter('available_object_ids', Parameter.Type.STRING_ARRAY,
                      sorted(self._catalog.objects)),
            Parameter('placement_area_names', Parameter.Type.STRING_ARRAY, list(self._areas)),
            Parameter('placement_area_colors', Parameter.Type.DOUBLE_ARRAY,
                      [value for area in self._areas.values() for value in area.color_rgba]),
        ])
        if not str(self.get_parameter('requested_placement_area').value).strip():
            self.set_parameters([Parameter(
                'requested_placement_area', Parameter.Type.STRING, next(iter(self._areas)))])

    def _start_tf_listener(self) -> None:
        """Listen to TF on a dedicated node and thread, independent of the busy executor."""
        self._tf_buffer = Buffer()
        self._tf_node = Node('manipulation_tf_listener', use_global_arguments=False)
        self._tf_listener = TransformListener(self._tf_buffer, self._tf_node, spin_thread=False)
        self._tf_executor = MultiThreadedExecutor(num_threads=2)
        self._tf_executor.add_node(self._tf_node)
        self._tf_thread = threading.Thread(
            target=self._tf_executor.spin, name='manipulation-tf-listener', daemon=True)
        self._tf_thread.start()

    def _create_force_feedback(self) -> ForceFeedback | None:
        params = self._params
        if not params.force_torque_enabled or not params.external_wrench_topic:
            return None  # configure_hardware reports a missing wrench topic.
        zeroed_topic = params.zeroed_wrench_topic
        if zeroed_topic.startswith('~/'):
            zeroed_topic = f'{self.get_fully_qualified_name()}/{zeroed_topic[2:]}'
        return ForceFeedback(
            ForceFeedbackSettings(
                wrench_topic=params.external_wrench_topic,
                zeroed_wrench_topic=zeroed_topic,
                startup_tare_samples=params.force_torque_startup_tare_samples,
                filter_time_constant_sec=params.force_filter_time_constant_sec,
                feedback_timeout_sec=params.force_feedback_timeout_sec,
            ),
            self._now,
            lambda: self.get_clock().now().to_msg(),
            self.get_logger(),
        )

    def _create_interfaces(self) -> None:
        params = self._params
        for topic, callback in (
            (params.diff_ik_state_topic, self._receive_diff_ik_state),
            (params.velocity_shaping_state_topic, self._receive_velocity_shaping_state),
        ):
            if topic:
                self.create_subscription(Bool, topic, callback, LATCHED)
        self.create_subscription(
            MultiviewObjectTrackArray, params.semantic_tracks_topic,
            self._receive_semantic_tracks, 10)
        self._ik_esdf_client = (
            self.create_client(SetBool, params.ik_esdf_enable_service)
            if params.ik_esdf_enable_service else None)
        self._markers = SceneMarkerPublisher(
            self.create_publisher(MarkerArray, params.perceived_markers_topic, LATCHED))
        self._gripper_pose_publisher = self.create_publisher(
            PoseStamped, params.end_effector_pose_topic, LATEST)
        self._motion_error_publisher = self.create_publisher(
            TwistStamped, params.motion_error_topic, LATEST)
        self._primitive_state_publisher = self.create_publisher(
            String, params.primitive_state_topic, LATCHED)
        for name, handler in (
            ('pick', self._handle_pick), ('place', self._handle_place),
            ('cancel', self._handle_cancel), ('home', self._handle_home),
            ('release', self._handle_release), ('cleanup', self._handle_cleanup),
        ):
            self.create_service(Trigger, f'~/{name}', handler)
        self.create_timer(1.0 / params.tick_rate_hz, self._tick)

    def configure_hardware(self) -> None:
        """Create the action-chunk controller and the pick and place primitives.

        Raises:
            ValueError: A robot parameter is missing or the profile is unknown.
        """
        params = self._params
        missing = params.missing_robot_configuration()
        if missing:
            raise ValueError('Set the robot parameters: ' + ', '.join(missing))
        profile = self._catalog.end_effectors.get(params.end_effector_profile)
        if profile is None:
            raise ValueError(f'Unknown end_effector_profile {params.end_effector_profile!r}')
        arm = ActionChunkMotionController(
            self, params.action_chunk_settings(profile.min_width_m, profile.max_width_m),
            self._tf_buffer)
        arm.set_velocity_multiplier(float(self.get_parameter('velocity_multiplier').value))
        self._pick = PickPrimitive(
            self._catalog, arm, arm, clock=self._now,
            motion_tolerances=params.tolerances('pick'),
            retreat_motion_tolerances=params.tolerances('lift'),
            lift_distance_m=params.lift_distance_m,
            grasp_settle_time_sec=params.grasp_settle_time_sec,
        )
        self._place = PlacePrimitive(
            self._catalog, arm, arm, clock=self._now,
            force_provider=self._force.contact_force_n if self._force else None,
            force_threshold_n=params.placement_force_threshold_n if self._force else 0.0,
            approach_speed_scale=params.placement_approach_speed_scale,
            motion_tolerances=params.tolerances('place'),
            release_dwell_time_sec=params.placement_release_dwell_time_sec,
            transport_orientation_xyzw=params.home_pose().orientation_xyzw,
            transport_motion_tolerances=params.transport_tolerances(),
        )
        self._arm = arm
        self._set_state('IDLE', 'Action-chunk arm and gripper ready')

    def prepare_shutdown(self) -> None:
        """Stop the TF and force feedback threads; call before ``destroy_node``."""
        if self._force is not None:
            self._force.shutdown()
        self._tf_executor.shutdown()
        self._tf_thread.join(timeout=1.0)
        self._tf_node.destroy_node()

    # Parameters and provider state.

    def _parameters_callback(self, parameters: list[Parameter]) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name != 'velocity_multiplier':
                continue
            value = float(parameter.value)
            if not 0.0 <= value <= 3.0:
                return SetParametersResult(
                    successful=False, reason='velocity_multiplier must be between 0 and 3')
            if self._arm is not None:
                self._arm.set_velocity_multiplier(value)
        return SetParametersResult(successful=True)

    def _parameters_changed(self, parameters: list[Parameter]) -> None:
        """Redraw the selected object and its grasps after the operator changes them."""
        if {parameter.name for parameter in parameters} & MARKER_PARAMETERS:
            self._publish_scene_markers()

    def _receive_diff_ik_state(self, message: Bool) -> None:
        self._diff_ik_active = bool(message.data)
        self.set_parameters([Parameter('diff_ik_active', value=self._diff_ik_active)])

    def _receive_velocity_shaping_state(self, message: Bool) -> None:
        self._velocity_shaping_active = bool(message.data)
        self.set_parameters([
            Parameter('velocity_shaping_active', value=self._velocity_shaping_active)])

    def _runtime(self, name: str):
        return self.get_parameter(name).value

    def _grasp_ranking(self) -> GraspRanking:
        return GraspRanking(
            profile=self._params.end_effector_profile,
            reach_xy_m=float(self._runtime('robot_reach_xy_m')),
            translation_weight=self._params.display_grasp_translation_weight,
            rotation_weight=self._params.display_grasp_rotation_weight,
        )

    # Perception and grasp selection.

    def _receive_semantic_tracks(self, message: MultiviewObjectTrackArray) -> None:
        """Replace the detections with the confirmed tracks, in the base frame."""
        base_frame = self._params.base_frame
        source_frame = message.base_frame_id or message.header.frame_id or base_frame
        transform = None
        if source_frame != base_frame:
            try:
                transform = self._tf_buffer.lookup_transform(
                    base_frame, source_frame, Time.from_msg(message.header.stamp),
                    timeout=Duration(seconds=0.2))
            except TransformException as error:
                self.get_logger().warning(
                    f'Ignoring semantic tracks in frame {source_frame!r}; cannot transform to '
                    f'{base_frame!r}: {error}', throttle_duration_sec=5.0)
                return
        detections, rejections = parse_tracks(
            message.tracks, self._catalog,
            (lambda pose: do_transform_pose(pose, transform)) if transform else (lambda pose: pose),
            self._now())
        self._log_tracks(message, detections, rejections)
        self._detections.replace(detections)
        self._publish_scene_markers()
        self._publish_state()
        if self._cleanup_active and self._cleanup_waiting and not self._home_active:
            self._cleanup_waiting = False
            self._start_cleanup_pick()

    def _log_tracks(self, message, detections: dict, rejections: Counter) -> None:
        if rejections.get('invalid_catalog_or_pose'):
            self.get_logger().warning(
                f'{rejections["invalid_catalog_or_pose"]} semantic tracks have no catalog '
                'object or an invalid pose', throttle_duration_sec=5.0)
        self.get_logger().debug(
            f'Semantic tracks: received={len(message.tracks)} accepted={len(detections)} '
            f'rejections={dict(rejections)}')

    def _grasp_ids(self, detection: Detection) -> tuple[str, ...]:
        """Return the IDs of the best displayed grasps of a detection, best first."""
        ranked = self._grasp_ranking().rank(
            self._catalog, detection.object_id, detection.pose, self._gripper_pose)
        count = max(1, int(self._runtime('display_grasp_count')))
        return tuple(grasp.grasp_id for grasp in ranked[:count])

    def _selectable(self) -> list[Detection]:
        """Return the fresh detections outside every area that have a reachable grasp."""
        return [
            detection for detection in self._detections.fresh(self._now())
            if not any(area.contains(detection.pose.position) for area in self._areas.values())
            and self._grasp_ids(detection)
        ]

    def _selectable_track(self, object_id: str) -> Detection | None:
        """Return the lowest-ID selectable track of a catalog object."""
        matching = [
            detection for detection in self._selectable() if detection.object_id == object_id]
        return min(matching, key=lambda item: track_sort_key(item.key)) if matching else None

    def _requested_object(self) -> tuple[str, Detection]:
        name = str(self._runtime('requested_object_id')).strip()
        if not name:
            raise ValueError('requested_object_id must not be empty')
        object_id = catalog_object_id(self._catalog, self._detections.object_id(name))
        detection = self._selectable_track(object_id)
        if detection is None:
            raise ValueError(
                f'Object {object_id!r} is not detected within reach, or was last seen more than '
                f'{self._params.detection_timeout_sec:.1f}s ago')
        return object_id, detection

    def _requested_area(self) -> PlacementArea:
        name = str(self._runtime('requested_placement_area'))
        if name not in self._areas:
            raise KeyError(f'Unknown placement area: {name}')
        return self._areas[name]

    # Operation services.

    def _handle_pick(self, request: Trigger.Request, response: Trigger.Response):
        if self._operation_state != 'IDLE':
            return _reply(response, False, f'Cannot pick while state is {self._operation_state}')
        if self._pick is None:
            return _reply(response, False, 'Coordinator hardware is not ready')
        try:
            object_id, detection = self._requested_object()
        except (KeyError, ValueError) as error:
            self._set_state('IDLE', str(error))
            return _reply(response, False, str(error))
        self._set_state('PICKING', 'Preparing controllers for pick operation')
        self._start_pick(object_id, detection)
        return _reply(response, True, 'Pick operation queued')

    def _start_pick(self, object_id: str, detection: Detection) -> PrimitiveResult:
        grasp_ids = self._grasp_ids(detection)
        result = self._pick.start(
            object_id, detection.pose, self._params.base_frame,
            end_effector_profile=self._params.end_effector_profile,
            timeout_sec=self._params.timeout_sec,
            preferred_grasp_id=grasp_ids[0] if grasp_ids else None,
        )
        if result.state != PrimitiveState.PREPARING:
            self._set_state('IDLE', result.message)
            return result
        self._active_primitive = self._pick
        self._refresh_selected_grasp()
        self._set_state('PICKING', 'Pick operation started')
        return result

    def _handle_place(self, request: Trigger.Request, response: Trigger.Response):
        if self._operation_state != 'HELD' or self._held_object is None:
            return _reply(response, False, 'No object is held; perform pick first')
        if self._place is None:
            return _reply(response, False, 'Coordinator hardware is not ready')
        try:
            area = self._requested_area()
        except KeyError as error:
            return _reply(response, False, str(error.args[0]))
        reference = self._params.home_pose()
        if not self._tare_force():
            return _reply(response, False, 'Force-torque feedback is not available for zeroing')
        self._set_state('PLACING', 'Preparing controllers for place operation')
        self._start_place(area, area.placement_pose(reference))
        return _reply(response, True, 'Place operation queued')

    def _tare_force(self) -> bool:
        return self._force is None or self._force.tare()

    def _start_place(self, area: PlacementArea, target: Pose) -> None:
        self.get_logger().info(
            f'Placement target area={area.name} surface_z={area.center.position[2]:.3f} '
            f'placement_z={target.position[2]:.3f}')
        result = self._place.start(
            self._held_object, target, self._params.base_frame,
            timeout_sec=self._params.timeout_sec,
            pre_placement_height_m=area.pre_placement_height_m,
        )
        if result.state != PrimitiveState.MOVING_TO_PREGRASP:
            self._set_state('HELD', result.message)
            return
        self._active_primitive = self._place
        self._set_state('PLACING', 'Place operation started')

    def _handle_home(self, request: Trigger.Request, response: Trigger.Response):
        if self._home_active:
            return _reply(
                response, False, f'Cannot go home while state is {self._operation_state}')
        if self._arm is None:
            return _reply(response, False, 'Coordinator hardware is not ready')
        if self._active_primitive is not None:
            self._abort_primitive()
        self._home_return_state = 'HELD' if self._held_object is not None else 'IDLE'
        if self._held_object is None:
            self._open_gripper(self._params.end_effector_profile)
        self._set_state('HOMING', 'Preparing controllers for home operation')
        self._start_home()
        return _reply(response, True, 'GoHome operation queued')

    def _open_gripper(self, profile_id: str) -> bool:
        profile = self._catalog.end_effectors[profile_id]
        return self._arm.start_gripper_command(
            profile.max_width_m, profile.default_max_effort_n, self._params.timeout_sec)

    def _start_home(self) -> bool:
        if not self._arm.start_pose_motion(
            self._params.home_pose(), self._params.base_frame, self._params.timeout_sec
        ):
            self._set_state(self._home_return_state, 'GoHome motion was rejected')
            return False
        self._home_active = True
        self._set_state('HOMING', 'Moving to home pose')
        return True

    def _handle_release(self, request: Trigger.Request, response: Trigger.Response):
        if self._operation_state != 'HELD' or self._held_object is None:
            return _reply(response, False, 'No object is held; nothing to release')
        if self._release_active or self._arm is None:
            return _reply(response, False, 'Release operation is already active')
        if not self._open_gripper(self._held_object.end_effector_profile):
            return _reply(response, False, 'Release gripper command was rejected')
        self._release_active = True
        self._set_state('RELEASING', 'Opening gripper to maximum width')
        return _reply(response, True, 'Release operation queued')

    def _handle_cancel(self, request: Trigger.Request, response: Trigger.Response):
        self._cleanup_active = False
        self._cleanup_area = ''
        if self._home_active:
            self._arm.cancel_pose_motion()
            self._home_active = False
            self._set_state('IDLE', 'GoHome cancelled')
            return _reply(response, True, self._status_message)
        if self._active_primitive is None:
            return _reply(response, False, 'No operation is in progress')
        if self._abort_primitive():
            self._set_state('HELD', 'Place cancelled; object remains held')
        else:
            self._set_state('IDLE', 'Pick cancelled')
        return _reply(response, True, self._status_message)

    def _abort_primitive(self) -> bool:
        """Cancel the active primitive; return whether an object remains held."""
        placing = self._active_primitive is self._place
        self._active_primitive.cancel()
        self._active_primitive = None
        if not placing:
            self._held_object = None
            self._selected_grasp_id = ''
        return placing

    # Clean-up: pick every detected object and place it on the area that lists it.

    def _handle_cleanup(self, request: Trigger.Request, response: Trigger.Response):
        if self._operation_state != 'IDLE' or self._home_active or self._release_active:
            return _reply(
                response, False, f'Cannot clean up while state is {self._operation_state}')
        if self._pick is None or self._place is None:
            return _reply(response, False, 'Coordinator hardware is not ready')
        if self._cleanup_candidate() is None:
            return _reply(response, False, 'No supported detected objects are ready for cleanup')
        self._cleanup_active = True
        self._cleanup_retries = 0
        self._cleanup_waiting = False
        self._set_state('PICKING', 'Cleanup started')
        self._start_cleanup_pick()
        started = self._active_primitive is not None
        return _reply(
            response, started, 'Cleanup operation queued' if started else self._status_message)

    def _cleanup_candidate(self) -> tuple[Detection, str] | None:
        """Return the lowest-ID selectable detection that an area lists, and that area."""
        destinations = {
            object_id: area.name for area in self._areas.values() for object_id in area.objects}
        candidates = [
            (detection, destinations[detection.object_id]) for detection in self._selectable()
            if detection.object_id in destinations
        ]
        if not candidates:
            return None
        return min(candidates, key=lambda item: track_sort_key(item[0].key))

    def _start_cleanup_pick(self) -> None:
        candidate = self._cleanup_candidate()
        if candidate is None:
            self._cleanup_active = False
            self._set_state('IDLE', 'Cleanup completed')
            return
        detection, self._cleanup_area = candidate
        self.set_parameters([Parameter('requested_object_id', value=detection.object_id)])
        self._publish_scene_markers()
        result = self._start_pick(detection.object_id, detection)
        if result.state == PrimitiveState.FAILED:
            self._retry_cleanup(result)

    def _place_cleanup_object(self) -> None:
        if not self._tare_force():
            self._cleanup_active = False
            self._set_state('HELD', 'Cleanup could not tare force feedback')
            return
        area = self._areas[self._cleanup_area]
        self._start_place(area, area.placement_pose(self._gripper_pose))

    def _retry_cleanup(self, result: PrimitiveResult) -> bool:
        """Retry the current clean-up step after a gripper error; ``False`` otherwise."""
        if result.code in GRIPPER_FAILURES:
            retry = self._start_cleanup_pick
        elif result.code in RELEASE_FAILURES and self._held_object and self._cleanup_area:
            retry = self._place_cleanup_object
        else:
            return False
        self._cleanup_retries += 1
        self.get_logger().warning(
            f'Cleanup gripper error: {result.message}; retrying '
            f'(attempt {self._cleanup_retries})')
        self._active_primitive = None
        retry()
        return True

    def _continue_cleanup(self) -> None:
        """Pick the next object once a tracker update newer than the last place arrives."""
        remaining = ', '.join(
            f'{detection.key} ({detection.pose.position[0]:.3f}, '
            f'{detection.pose.position[1]:.3f}, {detection.pose.position[2]:.3f})'
            for detection in self._detections)
        self.get_logger().info(f'Cleanup returned home; detected objects: {remaining or "none"}')
        if self._detections.generation > self._cleanup_generation:
            self._start_cleanup_pick()
            return
        self._cleanup_waiting = True
        self.get_logger().info('Cleanup is waiting for a newer semantic detection snapshot')

    # Periodic tick.

    def _tick(self) -> None:
        self._publish_gripper_state()
        if self._home_active:
            self._tick_home()
        elif self._release_active:
            self._tick_release()
        elif self._active_primitive is not None:
            result = self._active_primitive.tick()
            if self._active_primitive is self._pick:
                self._tick_pick(result)
            else:
                self._tick_place(result)

    def _publish_gripper_state(self) -> None:
        """Publish the end-effector pose and the error to the active target."""
        if self._arm is None:
            return
        frame_id = self._params.base_frame
        try:
            self._gripper_pose = self._arm.current_pose(frame_id)
        except ValueError:  # A transform with a non-unit quaternion.
            self._gripper_pose = None
        stamp = self.get_clock().now().to_msg()
        if self._gripper_pose is not None:
            message = PoseStamped()
            message.header.stamp, message.header.frame_id = stamp, frame_id
            pose = message.pose
            pose.position.x, pose.position.y, pose.position.z = self._gripper_pose.position
            (pose.orientation.x, pose.orientation.y, pose.orientation.z,
             pose.orientation.w) = self._gripper_pose.orientation_xyzw
            self._gripper_pose_publisher.publish(message)
        linear, angular = self._arm.motion_error(frame_id) or (np.zeros(3), np.zeros(3))
        error = TwistStamped()
        error.header.stamp, error.header.frame_id = stamp, frame_id
        error.twist.linear.x, error.twist.linear.y, error.twist.linear.z = map(float, linear)
        error.twist.angular.x, error.twist.angular.y, error.twist.angular.z = map(float, angular)
        self._motion_error_publisher.publish(error)

    def _tick_home(self) -> None:
        result = self._arm.tick_pose_motion()
        if result.status == ControlStatus.RUNNING:
            self._set_state('HOMING', result.message or 'Moving to home pose')
            return
        self._home_active = False
        if result.status != ControlStatus.SUCCEEDED:
            self._set_state(self._home_return_state, result.message or 'GoHome failed')
        elif self._cleanup_active:
            self._continue_cleanup()
        else:
            self._set_state(self._home_return_state, 'Home pose reached')

    def _tick_release(self) -> None:
        result = self._arm.tick_gripper_command()
        if result.status == ControlStatus.RUNNING:
            return
        self._release_active = False
        if result.status != ControlStatus.SUCCEEDED:
            self._set_state('HELD', result.message or 'Release failed')
            return
        self._held_object = None
        self._selected_grasp_id = ''
        self._set_state('IDLE', 'Object released; gripper fully open')

    def _tick_pick(self, result: PrimitiveResult) -> None:
        if result.state == PrimitiveState.SUCCEEDED:
            self.get_logger().info(f'Pick sequence succeeded: {result.message}')
            self._active_primitive = None
            self._held_object = result.held_object
            self._selected_grasp_id = result.held_object.grasp_id
            if self._cleanup_active:
                self._cleanup_retries = 0
                self._place_cleanup_object()
            else:
                self._set_state('HELD', 'Object picked successfully')
        elif result.state in FINISHED:
            if self._cleanup_active and self._retry_cleanup(result):
                return
            self.get_logger().error(f'Pick sequence {result.state.value}: {result.message}')
            self._cleanup_active = False
            self._active_primitive = None
            self._held_object = None
            self._selected_grasp_id = ''
            self._set_state('IDLE', result.message or 'Pick failed')
        else:
            self._refresh_selected_grasp()
            self._set_state('PICKING', result.message)

    def _tick_place(self, result: PrimitiveResult) -> None:
        if result.state == PrimitiveState.SUCCEEDED:
            self.get_logger().info(f'Place sequence succeeded: {result.message}')
            self._active_primitive = None
            self._held_object = None
            self._selected_grasp_id = ''
            self._home_return_state = 'IDLE'
            if self._cleanup_active:
                self._cleanup_retries = 0
                self._cleanup_generation = self._detections.generation
                if self._start_home():
                    self._set_state('HOMING', 'Cleanup: returning home before next object')
            else:
                self._set_state('IDLE', result.message or 'Object placed')
        elif result.state in FINISHED:
            if self._cleanup_active and self._retry_cleanup(result):
                return
            self.get_logger().error(f'Place sequence {result.state.value}: {result.message}')
            self._cleanup_active = False
            self._active_primitive = None
            self._set_state('HELD', result.message or 'Place failed; object remains held')
        else:
            self._set_state('PLACING', result.message)

    # State reporting.

    def _refresh_selected_grasp(self) -> None:
        grasp_id = self._active_primitive.grasp_id if self._active_primitive else ''
        if grasp_id and grasp_id != self._selected_grasp_id:
            self._selected_grasp_id = grasp_id
            self._publish_scene_markers()

    def _set_state(self, state: str, message: str) -> None:
        now = self._now()
        if state in ACTIVE_STATES and self._action_started_at is None:
            self._action_started_at = now
        if self._action_started_at is not None:
            message = f'{message} [{now - self._action_started_at:.2f}s]'
            if state not in ACTIVE_STATES:
                self._action_started_at = None
        if self._operation_state == state and self._status_message == message:
            return
        previous = self._operation_state
        self._operation_state = state
        self._status_message = message
        self._sync_ik_esdf(state)
        self._primitive_state_publisher.publish(String(data=state.lower()))
        self._log_state(previous, state, message)
        self._publish_scene_markers()
        self._publish_state()

    def _log_state(self, previous: str, state: str, message: str) -> None:
        """Log state changes and failures; progress messages only at debug level."""
        logger = self.get_logger()
        if state == 'IDLE' and 'failed' in message.lower():
            logger.error(f'Manipulation error: {message}')
        elif state in ('IDLE', 'HELD') and previous not in ('IDLE', state):
            logger.info(f'Manipulation sequence finished: {previous} -> {state}: {message}')
        elif state != previous:
            logger.info(f'Manipulation state: {previous} -> {state}: {message}')
        else:
            logger.debug(f'Manipulation state: {state}: {message}')

    def _sync_ik_esdf(self, state: str) -> None:
        """Keep the IK ESDF constraint off from the start of an operation until idle again.

        The object being grasped, carried or released would otherwise be an obstacle.
        """
        enable = state == 'IDLE'
        if self._ik_esdf_client is None or enable == self._ik_esdf_enabled:
            return
        if not self._ik_esdf_client.service_is_ready():
            self.get_logger().warning(
                f'IK ESDF service {self._ik_esdf_client.srv_name} is not available; '
                'will retry on the next state change', throttle_duration_sec=5.0)
            return
        self._ik_esdf_enabled = enable

        def done(future) -> None:
            result = future.result()
            if result is not None and result.success:
                return
            self._ik_esdf_enabled = None
            self.get_logger().error(
                f'IK ESDF {"enable" if enable else "disable"} failed: '
                f'{result.message if result is not None else "no response"}')

        self._ik_esdf_client.call_async(SetBool.Request(data=enable)).add_done_callback(done)

    def _publish_scene_markers(self) -> None:
        stamp = self.get_clock().now().to_msg()
        frame_id = self._params.base_frame
        name = str(self._runtime('requested_object_id')).strip()
        selected = None
        if name:
            try:
                selected = self._selectable_track(
                    catalog_object_id(self._catalog, self._detections.object_id(name)))
            except KeyError:
                selected = None
        markers = [Marker(action=Marker.DELETEALL), *area_markers(self._areas, frame_id, stamp)]
        end_effector = self._catalog.end_effectors.get(self._params.end_effector_profile)
        for detection in self._detections:
            is_selected = selected is not None and detection.key == selected.key
            markers.extend(detection_markers(
                self._catalog.get_object(detection.object_id), detection, frame_id, stamp,
                profile=self._params.end_effector_profile,
                end_effector=end_effector,
                grasp_ids=self._grasp_ids(detection) if is_selected else None))
        self._markers.publish(markers)

    def _publish_state(self) -> None:
        if self._detections:
            object_ids = sorted({detection.object_id for detection in self._selectable()})
        else:
            object_ids = sorted(self._catalog.objects)
        self.set_parameters([
            Parameter('operation_state', value=self._operation_state),
            Parameter('status_message', value=self._status_message),
            Parameter('selected_grasp_id', value=self._selected_grasp_id),
            Parameter('diff_ik_active', value=self._diff_ik_active),
            Parameter('velocity_shaping_active', value=self._velocity_shaping_active),
            Parameter('available_object_ids', Parameter.Type.STRING_ARRAY, object_ids),
        ])


def main(args: list[str] | None = None) -> None:
    """Run the coordinator; the hardware adapters are created in a background thread."""
    rclpy.init(args=args)
    node = ManipulationCoordinator()
    node._set_state('IDLE', 'Initializing robot arm and gripper')

    def configure_hardware() -> None:
        try:
            node.configure_hardware()
        except (KeyError, RuntimeError, ValueError) as error:
            node._set_state('IDLE', f'Hardware initialization failed: {error}')
            node.get_logger().error(str(error))

    threading.Thread(target=configure_hardware, daemon=True).start()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.prepare_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
