# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import rclpy
import viser
import numpy as np
import time
import os
import functools
from collections import deque
from geometry_msgs.msg import WrenchStamped, PoseStamped, TwistStamped
from tf2_msgs.msg import TFMessage
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image, JointState, LaserScan, PointCloud2, CameraInfo
from std_msgs.msg import String, Float64MultiArray
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException
from policy_execution_guardrails_msgs.msg import ConstraintInfluenceArray

from psv_core.discovery import DiscoveryService
from psv_core.scene_manager import SceneManager
from psv_core.urdf_loader import URDFLoader
from psv_core.tf_visualizer import TFVisualizer
from psv_core.widgets.ik_control import IKControlWidget
from psv_core.widgets.joint_control import JointControlWidget
from psv_core.controllers.client import ControllerManagerClient
from psv_core.controllers.manager import ControllerManager
from psv_core.widgets.controller_list import ControllerListWidget
from psv_core.controllers.publishers import CommandPublisher
from psv_core.render_backends.utils import pose_to_matrix_wxyz
from psv_core.scene_config import load_scene_config
from physics_sim_interfaces.msg import SimulationState


class TransformListenerWithCallback(TransformListener):
    """
    Extended TransformListener that calls user callbacks when TF messages arrive.
    
    This avoids the need for duplicate subscriptions just to track TF frequency.
    The callbacks are called AFTER the transforms are added to the buffer.
    """
    def __init__(
        self,
        buffer: Buffer,
        node: Node,
        *,
        tf_callback=None,
        tf_static_callback=None,
        spin_thread: bool = False,
        qos=None,
        static_qos=None
    ):
        # Store callbacks before calling parent __init__
        self._user_tf_callback = tf_callback
        self._user_tf_static_callback = tf_static_callback
        
        # Call parent constructor
        super().__init__(buffer, node, spin_thread=spin_thread, qos=qos, static_qos=static_qos)

    def callback(self, data: TFMessage) -> None:
        """Override to add user callback after processing."""
        super().callback(data)
        if self._user_tf_callback is not None:
            self._user_tf_callback(data)

    def static_callback(self, data: TFMessage) -> None:
        """Override to add user callback after processing."""
        super().static_callback(data)
        if self._user_tf_static_callback is not None:
            self._user_tf_static_callback(data)


class MessageStats:
    """Track message frequency statistics for a topic."""
    def __init__(self, window_size: int = 100):
        self._timestamps = deque(maxlen=window_size)
        self._window_size = window_size
    
    def record(self):
        """Record a message arrival timestamp."""
        self._timestamps.append(time.time())
    
    def get_stats(self) -> tuple:
        """Return (mean_hz, std_hz, count). Returns (0.0, 0.0, 0) if not enough data."""
        if len(self._timestamps) < 2:
            return (0.0, 0.0, len(self._timestamps))
        
        # Compute intervals
        timestamps = list(self._timestamps)
        intervals = [timestamps[i+1] - timestamps[i] for i in range(len(timestamps)-1)]
        
        if not intervals:
            return (0.0, 0.0, len(self._timestamps))
        
        mean_interval = np.mean(intervals)
        std_interval = np.std(intervals)
        
        mean_hz = 1.0 / mean_interval if mean_interval > 0 else 0.0
        # Propagate std: if T = 1/f, then dT/df = -1/f^2, so std_f ≈ std_T * f^2
        std_hz = std_interval * (mean_hz ** 2) if mean_interval > 0 else 0.0
        
        return (mean_hz, std_hz, len(self._timestamps))


class TimingStats:
    """Track execution time statistics for a method."""
    def __init__(self, window_size: int = 100):
        self._durations = deque(maxlen=window_size)
        self._window_size = window_size
        self._call_count = 0
    
    def record(self, duration_ms: float):
        """Record an execution duration in milliseconds."""
        self._durations.append(duration_ms)
        self._call_count += 1
    
    def get_stats(self) -> tuple:
        """Return (mean_ms, std_ms, max_ms, call_count)."""
        if not self._durations:
            return (0.0, 0.0, 0.0, 0)
        
        durations = list(self._durations)
        mean_ms = np.mean(durations)
        std_ms = np.std(durations)
        max_ms = np.max(durations)
        
        return (mean_ms, std_ms, max_ms, self._call_count)


class VisualizerNode(Node):
    def __init__(self):
        super().__init__("visualizer_node")
        self.get_logger().info("Starting VisualizerNode...")

        # Declare parameters
        self.declare_parameter("port", 8080)
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("theme", "light")
        self.declare_parameter("config_file", "")  # Path to sim config YAML

        port = self.get_parameter("port").value
        host = self.get_parameter("host").value
        
        # Load camera clipping planes from config file
        self._camera_clipping = {}  # camera_name -> {'near': float, 'far': float}
        self._load_camera_config()

        # Initialize Viser server
        self._server = viser.ViserServer(label="Physics Sim View", port=port, host=host)
        self._server.gui.configure_theme(control_width="large", show_logo=False, control_layout="fixed")

        # Camera folder (created before SceneManager so we can pass it)
        self._camera_folder = self._server.gui.add_folder("Cameras")
        
        # Initialize Components
        self._scene_manager = SceneManager(
            self._server,
            camera_folder=self._camera_folder,
            camera_toggle_callback=self._on_camera_toggle
        )
        self._urdf_loader = URDFLoader()
        self._discovery = DiscoveryService(self)
        
        # Controller Management
        self._controller_clients = {} # namespace -> ControllerManagerClient
        self._controller_managers = {} # namespace -> ControllerManager
        self._current_cm_namespace = None
        self._discovered_cm_namespaces = set() # all discovered controller manager namespaces
        self._command_publisher = CommandPublisher(self)
        self._controller_widget = ControllerListWidget(self._server, self._switch_controller_callback)
        self._poll_start_time = 0.0
        self._pending_poll_results = {'controllers': None, 'hw': None}
        self._poll_in_flight = False
        self._last_controller_warn_time = 0.0

        # Controller manager health tracking — prevents nonstop GUI
        # panel creation when the controller manager service is
        # discoverable but not actually functional.
        self._cm_consecutive_failures = 0
        self._cm_max_failures = 3       # mark unhealthy after N failures
        self._cm_healthy = True
        self._cm_backoff_until = 0.0     # time.time() before which polls are skipped
        self._cm_backoff_seconds = 5.0   # backoff duration after going unhealthy
        self._cm_error_markdown = None   # viser markdown handle for the error banner

        # Widgets
        self._ik_widgets = {} # service_name -> IKControlWidget
        self._ik_enabled_topics = set()
        self._joint_control = JointControlWidget(self._server, self._joint_command_callback, self._switch_controller_callback)
        
        self._joint_names = []
        self._joint_targets = {}
        self._joint_limits = {}
        self._ik_pub = self.create_publisher(PoseStamped, "/ik_target", 10)
        self._dynamic_publishers = {} # topic -> publisher
        self._twist_publishers = {} # topic -> publisher
        self._service_clients = {} # service_name -> client

        # Message frequency tracking
        self._message_stats = {}  # topic -> MessageStats (for subscribed topics)
        self._publish_stats = {}  # topic -> MessageStats (for published topics)
        self._publish_counts = {}  # topic -> count (for tracking outgoing messages)
        
        # Method timing telemetry
        self._timing_stats = {}  # method_name -> TimingStats
        self._main_loop_stats = TimingStats()
        self._last_spin_time = time.time()
        
        # GUI update throttling for joint states (limit to 20Hz)
        self._last_joint_gui_update = 0.0
        self._joint_gui_update_interval = 0.05  # 20Hz

        # TF Buffer with custom listener that tracks message frequency
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListenerWithCallback(
            self._tf_buffer, self,
            tf_callback=self._tf_message_callback,
            tf_static_callback=self._tf_static_message_callback
        )

        # Debug Folder
        self._debug_folder = self._server.gui.add_folder("Debug")
        
        with self._debug_folder:
            cb = self._server.gui.add_checkbox(label="Frames", initial_value=False)
            @cb.on_update
            def _(event):
                self._scene_manager.set_frame_visibility(event.target.value)

            cb_contacts = self._server.gui.add_checkbox(label="Contacts", initial_value=True)
            @cb_contacts.on_update
            def _(event):
                self._scene_manager.set_contact_visibility(event.target.value)
            
            # Enable contacts by default
            self._scene_manager.set_contact_visibility(True)

            cb_collisions = self._server.gui.add_checkbox(label="Collisions", initial_value=False)
            @cb_collisions.on_update
            def _(event):
                self._scene_manager.set_collision_visibility(event.target.value)

        # TF Visualizer
        self._tf_visualizer = TFVisualizer(self, self._server, parent_folder=self._debug_folder)

        # Subscriptions
        self._subscribed_topics = set()
        self._topic_subscriptions = {} # topic -> subscription object
        self._setup_subscriptions()
        
        self._camera_infos = {} # topic -> CameraInfo

        # Discovery Timer
        self.create_timer(2.0, self._discovery_callback)
        
        # Controller Poll Timer (4Hz)
        self.create_timer(0.25, self._controller_poll_callback)
        
        # IK Update Timer (30Hz)
        self.create_timer(1.0/30.0, self._ik_update_callback)
        
        # Joint Command Timer (30Hz) - publishes commands for enabled joint control groups
        self.create_timer(1.0/30.0, self._joint_command_timer_callback)
        
        # Status Print Timer (1Hz)
        self.create_timer(1.0, self._status_print_callback)
        self._status_start_time = time.time()
        
        # NOTE: Do NOT re-initialize _subscribed_topics here — it was already
        # populated by _setup_subscriptions() above.  Resetting it caused the
        # discovery callback to create duplicate subscriptions (the old ones
        # leaked because their keys were lost from the set).
        self._sensor_visibility = {}  # topic -> bool
        self._sensor_toggles = {}  # topic -> gui checkbox handle

        # GUI Folder
        self._gui_folder = self._server.gui.add_folder("Sensors")
        
        self.get_logger().info(f"VisualizerNode started on {host}:{port}")

    def _setup_subscriptions(self):
        # Subscribe to robot description
        topic = "robot_description"
        qos_profile_description = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = self.create_subscription(
            String, topic, self._robot_description_callback, qos_profile_description
        )
        self._topic_subscriptions[topic] = sub
        self._subscribed_topics.add(topic)
        
        # Joint states subscription will be handled dynamically based on discovery
        self._joint_state_subs = {} # topic -> subscription
        self._redundant_joint_topics = set() # topics that are subsets of other topics
        self._topic_joint_sets = {} # topic -> set(joint_names)
        self._consolidated_joint_positions = {} # joint_name -> position
        self._consolidated_joint_velocities = {} # joint_name -> velocity

    def _add_sensor_toggle(self, topic, sensor_type):
        """Add a GUI toggle for a sensor with subscribe/unsubscribe functionality."""
        self._sensor_visibility[topic] = True

        with self._gui_folder:
            cb = self._server.gui.add_checkbox(label=f"{sensor_type}: {topic}", initial_value=True)
            self._sensor_toggles[topic] = cb

            @cb.on_update
            def _(event, t=topic, st=sensor_type):
                enabled = event.target.value
                self._sensor_visibility[t] = enabled
                
                if enabled:
                    # Resubscribe to the topic
                    self._subscribe_sensor(t, st)
                    self.get_logger().info(f"Subscribed to {st}: {t}")
                else:
                    # Unsubscribe from the topic
                    self._unsubscribe_sensor(t, st)
                    self.get_logger().info(f"Unsubscribed from {st}: {t}")

    def _on_camera_toggle(self, topic: str, enabled: bool):
        """Callback when camera toggle is changed in CameraVisualizer.
        
        Args:
            topic: Camera topic name
            enabled: Whether camera visualization is enabled
        """
        self._sensor_visibility[topic] = enabled
        
        if enabled:
            self._subscribe_sensor(topic, "camera")
            self.get_logger().info(f"Subscribed to camera: {topic}")
        else:
            self._unsubscribe_sensor(topic, "camera")
            self.get_logger().info(f"Unsubscribed from camera: {topic}")
    
    def _subscribe_sensor(self, topic, sensor_type):
        """Subscribe to a sensor topic."""
        if topic in self._topic_subscriptions:
            return  # Already subscribed
        
        if sensor_type == "camera":
            sub = self.create_subscription(
                Image, topic, lambda msg, t=topic: self._camera_callback(msg, t), 
                rclpy.qos.qos_profile_system_default
            )
            self._topic_subscriptions[topic] = sub
            self._subscribed_topics.add(topic)
            
            # Also subscribe to camera_info if not already
            if "image_raw" in topic:
                info_topic = topic.replace("image_raw", "camera_info")
            else:
                parts = topic.split('/')
                if len(parts) > 1:
                    parts[-1] = "camera_info"
                    info_topic = "/".join(parts)
                else:
                    info_topic = topic + "/camera_info"
            
            if info_topic not in self._topic_subscriptions:
                sub_info = self.create_subscription(
                    CameraInfo, info_topic, lambda msg, t=topic: self._camera_info_callback(msg, t),
                    rclpy.qos.qos_profile_system_default
                )
                self._topic_subscriptions[info_topic] = sub_info
                self._subscribed_topics.add(info_topic)
                
        elif sensor_type == "lidar":
            msg_type = LaserScan
            for topic_name, topic_types in self.get_topic_names_and_types():
                if topic_name == topic and "sensor_msgs/msg/PointCloud2" in topic_types:
                    msg_type = PointCloud2
                    break
            sub = self.create_subscription(
                msg_type, topic, lambda msg, t=topic: self._lidar_callback(msg, t),
                rclpy.qos.qos_profile_system_default
            )
            self._topic_subscriptions[topic] = sub
            self._subscribed_topics.add(topic)
            
        elif sensor_type == "wrench":
            sub = self.create_subscription(
                WrenchStamped, topic, lambda msg, t=topic: self._wrench_callback(msg, t),
                rclpy.qos.qos_profile_system_default
            )
            self._topic_subscriptions[topic] = sub
            self._subscribed_topics.add(topic)
            
        elif sensor_type == "constraints":
            sub = self.create_subscription(
                ConstraintInfluenceArray, topic, lambda msg, t=topic: self._constraint_callback(msg, t),
                rclpy.qos.qos_profile_system_default
            )
            self._topic_subscriptions[topic] = sub
            self._subscribed_topics.add(topic)
    
    def _unsubscribe_sensor(self, topic, sensor_type):
        """Unsubscribe from a sensor topic."""
        if topic in self._topic_subscriptions:
            self.destroy_subscription(self._topic_subscriptions[topic])
            del self._topic_subscriptions[topic]
            self._subscribed_topics.discard(topic)
        
        # For cameras, also unsubscribe from camera_info
        if sensor_type == "camera":
            if "image_raw" in topic:
                info_topic = topic.replace("image_raw", "camera_info")
            else:
                parts = topic.split('/')
                if len(parts) > 1:
                    parts[-1] = "camera_info"
                    info_topic = "/".join(parts)
                else:
                    info_topic = topic + "/camera_info"
            
            if info_topic in self._topic_subscriptions:
                self.destroy_subscription(self._topic_subscriptions[info_topic])
                del self._topic_subscriptions[info_topic]
                self._subscribed_topics.discard(info_topic)

    def _cleanup_disconnected_topics(self, resources):
        """Remove subscriptions and GUI elements for topics that no longer exist."""
        # Build set of all currently available topics from discovery
        available_topics = set()
        for key in ["cameras", "lidars", "wrenches", "constraints", "simulation_state"]:
            available_topics.update(resources.get(key, []))
        
        # Also add camera_info topics (derived from camera topics)
        for camera_topic in resources.get("cameras", []):
            if "image_raw" in camera_topic:
                info_topic = camera_topic.replace("image_raw", "camera_info")
            else:
                parts = camera_topic.split('/')
                if len(parts) > 1:
                    parts[-1] = "camera_info"
                    info_topic = "/".join(parts)
                else:
                    info_topic = camera_topic + "/camera_info"
            available_topics.add(info_topic)
        
        # Find topics that we subscribed to but are no longer available
        topics_to_remove = []
        for topic in self._subscribed_topics:
            # Skip robot_description (transient local, always keep)
            if topic == "robot_description" or topic.endswith("robot_description"):
                continue
            
            # Check if topic is no longer available
            if topic not in available_topics:
                topics_to_remove.append(topic)
        
        # Remove disconnected topics
        for topic in topics_to_remove:
            self.get_logger().info(f"Topic disconnected, removing: {topic}")
            
            # Destroy subscription
            if topic in self._topic_subscriptions:
                self.destroy_subscription(self._topic_subscriptions[topic])
                del self._topic_subscriptions[topic]
            
            # Remove from subscribed topics set
            self._subscribed_topics.discard(topic)
            
            # Remove GUI toggle if exists
            if topic in self._sensor_toggles:
                self._sensor_toggles[topic].remove()
                del self._sensor_toggles[topic]
            
            # Remove visibility tracking
            if topic in self._sensor_visibility:
                del self._sensor_visibility[topic]
            
            # Remove camera info cache if exists
            if topic in self._camera_infos:
                del self._camera_infos[topic]
            
            # Clear scene visualizations for the topic
            if hasattr(self._scene_manager, 'camera_viz'):
                self._scene_manager.camera_viz.remove(topic)
            if hasattr(self._scene_manager, 'lidar_viz'):
                self._scene_manager.lidar_viz.remove(topic)
            if hasattr(self._scene_manager, 'wrench_viz'):
                self._scene_manager.wrench_viz.remove(topic)
            if hasattr(self._scene_manager, 'constraint_viz'):
                self._scene_manager.constraint_viz.remove(topic)
        
        # Also cleanup joint state topics that disappeared
        available_joint_topics = set(resources.get("joint_states", []))
        joint_topics_to_remove = []
        for topic in self._joint_state_subs:
            if topic not in available_joint_topics:
                joint_topics_to_remove.append(topic)
        
        for topic in joint_topics_to_remove:
            self.get_logger().info(f"Joint state topic disconnected, removing: {topic}")
            self.destroy_subscription(self._joint_state_subs[topic])
            del self._joint_state_subs[topic]
            self._topic_joint_sets.pop(topic, None)
            self._redundant_joint_topics.discard(topic)

    def _discovery_callback(self):
        start_time = time.time()
        
        resources = self._discovery.discover_resources()
        
        # Cleanup disconnected topics
        self._cleanup_disconnected_topics(resources)
        
        # Discover joint states
        for topic in resources["joint_states"]:
            if topic in self._redundant_joint_topics:
                continue
            
            if topic not in self._joint_state_subs:
                sub = self.create_subscription(
                    JointState, topic, lambda msg, t=topic: self._joint_states_callback(msg, t), rclpy.qos.qos_profile_system_default
                )
                self._joint_state_subs[topic] = sub
                self.get_logger().info(f"Subscribed to joint states: {topic}")

        # Discover IK Controllers
        # We look for services ending in 'ik_enable' with type SetBool
        service_names_and_types = self.get_service_names_and_types()
        ik_services = []
        for name, types in service_names_and_types:
            if 'ik_enable' in name and 'std_srvs/srv/SetBool' in types:
                ik_services.append(name)
        
        for srv_name in ik_services:
            if srv_name not in self._ik_widgets:
                # Create new widget
                # Name heuristic: /panda/arm/ik_enable -> panda_arm_ik
                # Remove leading slash, replace slashes with underscores
                clean_name = srv_name.strip('/').replace('/', '_')
                if clean_name.endswith('_ik_enable'):
                    clean_name = clean_name[:-10] # remove _ik_enable
                widget_name = f"IK: {clean_name}"
                
                cb = functools.partial(self._ik_enable_callback, service_name=srv_name)
                widget = IKControlWidget(self._server, self._publish_twist_callback, cb, name=widget_name)
                self._ik_widgets[srv_name] = widget
                
                # Determine initial position from kinematic chain
                # Heuristic: try to find the end effector link
                # We need to know which joints are controlled by this IK controller
                # Since we don't have that info easily, we'll try to guess based on the name
                # e.g. "panda_arm" -> look for "panda_link8" or "panda_hand"
                
                initial_pos = [0.5, 0.0, 0.5]
                initial_rot = [1.0, 0.0, 0.0, 0.0]
                
                # Try to find a suitable frame
                frames = self._tf_visualizer.get_known_frames()
                best_frame = None
                
                # 1. Try exact match with "hand" or "ee" or "tool"
                candidates = [f for f in frames if "hand" in f or "ee" in f or "tool" in f or "gripper" in f or "tip" in f]
                
                # Filter candidates that match the controller name
                # e.g. if controller is "panda_arm", we prefer "panda_hand" over "other_hand"
                name_parts = clean_name.split('_')
                if candidates:
                    scored_candidates = []
                    for cand in candidates:
                        score = 0
                        for part in name_parts:
                            if part in cand:
                                score += 1
                        scored_candidates.append((score, cand))
                    
                    scored_candidates.sort(key=lambda x: x[0], reverse=True)
                    if scored_candidates[0][0] > 0:
                        best_frame = scored_candidates[0][1]
                
                # 2. If no good candidate, try the last link in the URDF that matches the name
                if not best_frame and self._joint_names:
                     # This is hard without knowing the chain.
                     # Let's just pick the last frame in the TF list that matches the name
                     matching_frames = [f for f in frames if any(part in f for part in name_parts)]
                     if matching_frames:
                         best_frame = matching_frames[-1] # Heuristic: last one might be end effector

                if best_frame:
                    res = self._get_transform(best_frame)
                    if res:
                        initial_pos, initial_rot = res
                        self.get_logger().info(f"Initialized IK handle at {best_frame}")

                # Create handle
                widget.create_handle(
                    f"{clean_name}_target", initial_pos, initial_rot, lambda pos, rot: None
                )
                
                self.get_logger().info(f"Created IK widget for {srv_name}")

        # Discover controller managers
        if resources["controller_managers"]:
            new_namespaces = []
            for service_name in resources["controller_managers"]:
                # service_name ends with /list_controllers
                # We expect .../controller_manager/list_controllers
                suffix = "/controller_manager/list_controllers"
                if service_name.endswith(suffix):
                    ns = service_name[:-len(suffix)]
                    # If ns is empty, it means root namespace (or just /controller_manager...)
                    # If service is /controller_manager/list_controllers, ns is ""
                    
                    # Skip if already discovered
                    if ns in self._discovered_cm_namespaces:
                        continue
                    
                    self._discovered_cm_namespaces.add(ns)
                    self.get_logger().info(f"Found controller manager in namespace: '{ns}'")
                    
                    # Create client and manager for this namespace
                    client = ControllerManagerClient(self, ns)
                    manager = ControllerManager(client)
                    self._controller_clients[ns] = client
                    self._controller_managers[ns] = manager
                    new_namespaces.append(ns)
                    
            # Select active CM: prefer namespaced CMs over root ("").
            # A root-namespace CM is often a phantom/stale service or a
            # secondary node that may not expose all controllers.
            if self._current_cm_namespace is None and new_namespaces:
                namespaced = [n for n in new_namespaces if n]
                self._current_cm_namespace = namespaced[0] if namespaced else new_namespaces[0]
                self.get_logger().info(f"Active controller manager: '{self._current_cm_namespace}'")

        # Discover robot descriptions
        for topic in resources["robot_description"]:
            if topic not in self._subscribed_topics and topic.endswith("robot_description"):
                qos_profile_description = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                sub = self.create_subscription(
                    String, topic, self._robot_description_callback, qos_profile_description
                )
                self._topic_subscriptions[topic] = sub
                self._subscribed_topics.add(topic)
                self.get_logger().info(f"Subscribed to robot description: {topic}")

        for topic in resources["cameras"]:
            # Skip if already subscribed (CameraVisualizer handles its own toggles)
            if topic in self._subscribed_topics:
                continue
            self._subscribe_sensor(topic, "camera")
            self._sensor_visibility[topic] = True  # Track visibility for camera callback
            self.get_logger().info(f"Subscribed to camera: {topic}")

        for topic in resources["lidars"]:
            # Skip if already have a toggle (topic was already discovered)
            if topic in self._sensor_toggles:
                continue
            self._subscribe_sensor(topic, "lidar")
            self._add_sensor_toggle(topic, "lidar")
            self.get_logger().info(f"Subscribed to lidar: {topic}")

        for topic in resources["wrenches"]:
            # Skip if already have a toggle (topic was already discovered)
            if topic in self._sensor_toggles:
                continue
            self._subscribe_sensor(topic, "wrench")
            self._add_sensor_toggle(topic, "wrench")
            self.get_logger().info(f"Subscribed to wrench: {topic}")

        for topic in resources["constraints"]:
            # Skip if already have a toggle (topic was already discovered)
            if topic in self._sensor_toggles:
                continue
            self._subscribe_sensor(topic, "constraints")
            self._add_sensor_toggle(topic, "constraints")
            self.get_logger().info(f"Subscribed to constraints: {topic}")
                
        for topic in resources["simulation_state"]:
            if topic not in self._subscribed_topics:
                sub = self.create_subscription(
                    SimulationState, topic, lambda msg, t=topic: self._simulation_state_callback(msg, t), rclpy.qos.qos_profile_system_default
                )
                self._topic_subscriptions[topic] = sub  # store for proper cleanup
                self._subscribed_topics.add(topic)
                self.get_logger().info(f"Subscribed to simulation state: {topic}")
        
        # Record timing
        self._record_timing("discovery", (time.time() - start_time) * 1000)

    def _tf_message_callback(self, msg: TFMessage):
        """Callback for /tf messages - for frequency tracking via TransformListener."""
        self._record_message('/tf')

    def _tf_static_message_callback(self, msg: TFMessage):
        """Callback for /tf_static messages - for frequency tracking via TransformListener."""
        self._record_message('/tf_static')

    def _get_transform(self, frame_id):
        try:
            if self._tf_buffer.can_transform("world", frame_id, rclpy.time.Time()):
                trans = self._tf_buffer.lookup_transform("world", frame_id, rclpy.time.Time())
                t = trans.transform.translation
                r = trans.transform.rotation
                return (t.x, t.y, t.z), (r.w, r.x, r.y, r.z) # pos, wxyz
            return None
        except TransformException as e:
            self.get_logger().warn(f"TF Exception: {e}. Resetting TF buffer.")
            self._tf_buffer.clear()
            return None
        except Exception as e:
            self.get_logger().warn(f"Error getting transform: {e}")
            return None

    def _record_message(self, topic: str):
        """Record a message arrival for frequency tracking."""
        if topic not in self._message_stats:
            self._message_stats[topic] = MessageStats()
        self._message_stats[topic].record()

    def _record_publish(self, topic: str):
        """Record a message publication with frequency tracking."""
        if topic not in self._publish_counts:
            self._publish_counts[topic] = 0
        self._publish_counts[topic] += 1
        
        # Also track frequency
        if topic not in self._publish_stats:
            self._publish_stats[topic] = MessageStats()
        self._publish_stats[topic].record()

    def _record_timing(self, method_name: str, duration_ms: float):
        """Record method execution time."""
        if method_name not in self._timing_stats:
            self._timing_stats[method_name] = TimingStats()
        self._timing_stats[method_name].record(duration_ms)

    def _status_print_callback(self):
        """Print consolidated status information every second."""
        # Track main loop timing
        now = time.time()
        loop_dt = (now - self._last_spin_time) * 1000  # ms
        self._last_spin_time = now
        self._main_loop_stats.record(loop_dt)
        
        uptime = now - self._status_start_time
        
        lines = []
        lines.append("=" * 80)
        lines.append(f"  PHYSICS SIM VIEW STATUS  |  Uptime: {uptime:.1f}s")
        lines.append("=" * 80)
        
        # Main loop timing
        loop_mean, loop_std, loop_max, loop_count = self._main_loop_stats.get_stats()
        loop_hz = 1000.0 / loop_mean if loop_mean > 0 else 0.0
        lines.append("")
        lines.append("  MAIN LOOP:")
        lines.append("  " + "-" * 76)
        lines.append(f"    Status callback rate: {loop_hz:.1f} Hz (period: {loop_mean:.1f} ± {loop_std:.1f} ms, max: {loop_max:.1f} ms)")
        
        # Method timing telemetry
        lines.append("")
        lines.append("  METHOD TELEMETRY:")
        lines.append("  " + "-" * 76)
        if self._timing_stats:
            for method_name in sorted(self._timing_stats.keys()):
                stats = self._timing_stats[method_name]
                mean_ms, std_ms, max_ms, call_count = stats.get_stats()
                lines.append(f"    {method_name:<35} {mean_ms:6.2f} ± {std_ms:5.2f} ms (max: {max_ms:6.2f} ms, calls: {call_count})")
        else:
            lines.append("    (no data)")
        
        # Subscriptions with frequency stats - only active (non-redundant) topics
        lines.append("")
        lines.append("  SUBSCRIBED TOPICS (active):")
        lines.append("  " + "-" * 76)
        
        # Filter to only show topics that are actively subscribed (not redundant, not unsubscribed)
        active_topics = set(self._message_stats.keys()) - self._redundant_joint_topics
        if active_topics:
            for topic in sorted(active_topics):
                stats = self._message_stats[topic]
                mean_hz, std_hz, count = stats.get_stats()
                if mean_hz > 0:
                    lines.append(f"    {topic:<50} {mean_hz:6.1f} ± {std_hz:5.1f} Hz")
                else:
                    lines.append(f"    {topic:<50} (no data)")
        else:
            lines.append("    (none)")
        
        # Publishers - show those with activity and their frequency
        lines.append("")
        lines.append("  PUBLISHED TOPICS:")
        lines.append("  " + "-" * 76)
        
        active_publishers = {t: c for t, c in self._publish_counts.items() if c > 0}
        if active_publishers:
            for topic in sorted(active_publishers.keys()):
                count = active_publishers[topic]
                # Get frequency stats if available
                if topic in self._publish_stats:
                    stats = self._publish_stats[topic]
                    mean_hz, std_hz, _ = stats.get_stats()
                    if mean_hz > 0:
                        lines.append(f"    {topic:<40} {count:6d} msgs  {mean_hz:6.1f} ± {std_hz:5.1f} Hz")
                    else:
                        lines.append(f"    {topic:<40} {count:6d} msgs")
                else:
                    lines.append(f"    {topic:<40} {count:6d} msgs")
        else:
            lines.append("    (none)")
        
        # Controller Manager status
        lines.append("")
        lines.append("  CONTROLLER MANAGERS:")
        lines.append("  " + "-" * 76)
        if self._discovered_cm_namespaces:
            for ns in sorted(self._discovered_cm_namespaces):
                display_ns = ns if ns else "(root)"
                is_current = " [ACTIVE]" if ns == self._current_cm_namespace else ""
                lines.append(f"    {display_ns}{is_current}")
        else:
            lines.append("    (none discovered)")
        
        # IK Widgets status
        lines.append("")
        lines.append("  IK CONTROLLERS:")
        lines.append("  " + "-" * 76)
        if self._ik_widgets:
            for srv_name, widget in self._ik_widgets.items():
                enabled = "ENABLED" if widget._enable_cb.value else "disabled"
                frame = widget.get_selected_frame()
                lines.append(f"    {widget.name:<30} [{enabled:8}] frame: {frame}")
        else:
            lines.append("    (none)")
        
        # TF and Joint state summary (compact)
        lines.append("")
        lines.append("  SUMMARY:")
        lines.append("  " + "-" * 76)
        known_frames = self._tf_visualizer.get_known_frames()
        cached_frames = len(self._tf_visualizer._transform_cache)
        lines.append(f"    TF frames: {len(known_frames)} known, {cached_frames} cached")
        lines.append(f"    Joints: {len(self._consolidated_joint_positions)} consolidated from {len(self._topic_joint_sets)} topics")
        
        lines.append("=" * 80)
        
        # Print all at once
        self.get_logger().info("\n" + "\n".join(lines))

    def _simulation_state_callback(self, msg, topic):
        start_time = time.time()
        self._record_message(topic)
        self._scene_manager.update_simulation_state(msg)
        self._record_timing("sim_state_cb", (time.time() - start_time) * 1000)

    def _load_camera_config(self):
        """Load camera near/far clipping planes from config YAML file."""
        config_file = self.get_parameter("config_file").value
        
        if not config_file:
            self.get_logger().debug("No config_file specified, using default camera clipping planes")
            return
        
        if not os.path.exists(config_file):
            self.get_logger().warn(f"Config file not found: {config_file}")
            return
        
        try:
            config = load_scene_config(config_file)
            
            # Parse cameras from 'cameras' section
            if 'cameras' in config:
                for cam_data in config['cameras']:
                    cam_name = cam_data.get('name')
                    if cam_name:
                        self._camera_clipping[cam_name] = {
                            'near': cam_data.get('near', 0.01),
                            'far': cam_data.get('far', 100.0),
                        }
            
            # Parse cameras from 'bodies/sensors' section (physics_sim format)
            if 'bodies' in config:
                for body in config['bodies']:
                    if 'sensors' in body:
                        for sensor in body['sensors']:
                            if sensor.get('type') == 'camera':
                                cam_name = sensor.get('name')
                                params = sensor.get('params', {})
                                if cam_name:
                                    self._camera_clipping[cam_name] = {
                                        'near': params.get('near', 0.01),
                                        'far': params.get('far', 100.0),
                                    }
            
            if self._camera_clipping:
                self.get_logger().info(f"Loaded clipping planes for {len(self._camera_clipping)} cameras from config")
                for cam_name, clip in self._camera_clipping.items():
                    self.get_logger().debug(f"  {cam_name}: near={clip['near']}, far={clip['far']}")
                    
        except Exception as e:
            self.get_logger().error(f"Failed to load camera config: {e}")

    def _get_camera_clipping(self, topic: str) -> tuple:
        """Get camera near/far clipping planes from loaded config.
        
        Extracts camera name from topic (e.g., /cam_left/color/image_raw -> cam_left)
        and looks up the clipping planes from the config file.
        
        Returns:
            (near, far) tuple with clipping plane distances in meters.
            Defaults to (0.01, 100.0) if not found in config.
        """
        # Extract camera name from topic
        # Topic format: /<cam_name>/color/image_raw or /<cam_name>/depth/image_raw
        parts = topic.strip('/').split('/')
        if len(parts) >= 1:
            cam_name = parts[0]
        else:
            return (0.01, 100.0)
        
        # Look up in cached config
        if cam_name in self._camera_clipping:
            clip = self._camera_clipping[cam_name]
            return (clip['near'], clip['far'])
        
        # Not in config, return defaults
        return (0.01, 100.0)

    def _camera_info_callback(self, msg, topic):
        self._record_message(topic)
        self._camera_infos[topic] = msg

    def _camera_callback(self, msg, topic):
        self._record_message(topic)
        if not self._sensor_visibility.get(topic, True):
            self._scene_manager.camera_viz.remove(topic)
            return

        frame_id = msg.header.frame_id
        res = self._get_transform(frame_id)
        tf_error = None
        T = None
        
        if res:
            pos, wxyz = res
            # Convert to matrix for camera viz
            T = pose_to_matrix_wxyz(pos, wxyz)
        else:
            # TF not available - provide error message
            tf_error = f"Cannot transform '{frame_id}' to 'world'"
        
        info_msg = self._camera_infos.get(topic)
        near, far = self._get_camera_clipping(topic)
        self._scene_manager.update_camera(topic, msg, info_msg, T, frame_id, tf_error, near, far)

    def _lidar_callback(self, msg, topic):
        self._record_message(topic)
        if not self._sensor_visibility.get(topic, True):
            self._scene_manager.lidar_viz.remove(topic)
            return

        res = self._get_transform(msg.header.frame_id)
        if res:
            pos, wxyz = res
            T = pose_to_matrix_wxyz(pos, wxyz)
            self._scene_manager.update_lidar(topic, msg, T)

    def _wrench_callback(self, msg, topic):
        self._record_message(topic)
        if not self._sensor_visibility.get(topic, True):
            self._scene_manager.wrench_viz.remove(topic)
            return

        res = self._get_transform(msg.header.frame_id)
        T = None
        if res:
            pos, wxyz = res
            T = pose_to_matrix_wxyz(pos, wxyz)
        else:
            self.get_logger().warn(f"Wrench [{topic}]: Could not transform frame '{msg.header.frame_id}' to 'world'", throttle_duration_sec=2.0)
            
        self._scene_manager.update_wrench(topic, msg, T)

    def _constraint_callback(self, msg, topic):
        self._record_message(topic)
        if not self._sensor_visibility.get(topic, True):
            self._scene_manager.constraint_viz.remove(topic)
            return
        
        self._scene_manager.update_constraint(topic, msg)

    def _robot_description_callback(self, msg):
        self._record_message("robot_description")
        self.get_logger().info(f"Received robot description: {len(msg.data)} bytes")
        try:
            urdf_model = self._urdf_loader.load(msg.data)
            self._urdf_loader.print_summary()
            self._scene_manager.add_robot_model("main_robot", urdf_model)
            
            self._joint_names = []
            self._joint_limits = {}
            self._joint_velocity_limits = {}
            self._joint_order_map = {}

            # Get detailed joint info
            joint_info = self._urdf_loader.get_joint_info()
            
            for joint_name, info in joint_info.items():
                self._joint_names.append(joint_name)
                limits = info['limits']
                self._joint_limits[joint_name] = (limits['min'], limits['max'])
                self._joint_velocity_limits[joint_name] = limits.get('velocity', 1.0)
                self._joint_order_map[joint_name] = info['index']
            
            # Sort joint names by index
            self._joint_names.sort(key=lambda x: self._joint_order_map[x])

        except Exception as e:
            self.get_logger().error(f"Failed to load URDF: {e}")

    def _joint_states_callback(self, msg, topic):
        start_time = time.time()
        self._record_message(topic)
        
        # Track which joints this topic provides
        current_joints = set(msg.name)
        self._topic_joint_sets[topic] = current_joints
        
        # Check for redundant topics (subsets of other topics)
        self._check_redundant_topics()
        
        # Map joint names to positions and velocities
        joint_positions = dict(zip(msg.name, msg.position))
        joint_velocities = {}
        if len(msg.velocity) == len(msg.name):
            joint_velocities = dict(zip(msg.name, msg.velocity))
        
        # Consolidate into the global dictionaries (always update internal state)
        self._consolidated_joint_positions.update(joint_positions)
        self._consolidated_joint_velocities.update(joint_velocities)
        
        # Update internal targets to match current state
        for name, pos in joint_positions.items():
            self._joint_targets[name] = pos
        
        # Throttle GUI updates to reduce Viser overhead (20Hz)
        now = time.time()
        if now - self._last_joint_gui_update >= self._joint_gui_update_interval:
            self._last_joint_gui_update = now
            for name, pos in joint_positions.items():
                vel = joint_velocities.get(name, 0.0)
                self._joint_control.update_joint(name, pos, vel)
        
        self._record_timing("joint_states_cb", (time.time() - start_time) * 1000)
    
    def _check_redundant_topics(self):
        """Check if any joint state topic is a subset of another and unsubscribe from redundant ones."""
        topics = list(self._topic_joint_sets.keys())
        
        for topic_a in topics:
            if topic_a in self._redundant_joint_topics:
                continue
            
            joints_a = self._topic_joint_sets.get(topic_a, set())
            if not joints_a:
                continue
            
            for topic_b in topics:
                if topic_a == topic_b or topic_b in self._redundant_joint_topics:
                    continue
                
                joints_b = self._topic_joint_sets.get(topic_b, set())
                if not joints_b:
                    continue
                
                # Check if topic_a is a strict subset of topic_b
                if joints_a < joints_b:  # strict subset
                    self.get_logger().info(f"Topic '{topic_a}' is a subset of '{topic_b}', unsubscribing from '{topic_a}'")
                    self._unsubscribe_joint_state_topic(topic_a)
                    break
    
    def _unsubscribe_joint_state_topic(self, topic):
        """Unsubscribe from a redundant joint state topic."""
        if topic in self._joint_state_subs:
            self.destroy_subscription(self._joint_state_subs[topic])
            del self._joint_state_subs[topic]
        
        self._redundant_joint_topics.add(topic)
        self.get_logger().info(f"Unsubscribed from redundant joint state topic: {topic}")

    def _joint_command_callback(self, controller_name, controller_type, topic, joint_values):
        # Check if IK is enabled for this group
        if "Velocity" in controller_type:
            for ik_topic in self._ik_enabled_topics:
                # Heuristic: check if topics are related
                # IK Topic: .../arm/twist_cmd
                # Joint Topic: .../arm/joint_vel_cmd
                # We check if they share a common prefix (e.g. up to the last part)
                ik_prefix = ik_topic.rsplit('/', 1)[0]
                joint_prefix = topic.rsplit('/', 1)[0]
                
                if ik_prefix in topic or joint_prefix in ik_topic:
                    return

        if not topic or topic == "Unknown":
            self.get_logger().warn(f"Cannot publish command for {controller_name}: No topic selected")
            return

        # Create publisher if needed
        if topic not in self._dynamic_publishers:
            msg_type = Float64MultiArray
            if "JointTrajectoryController" in controller_type:
                from trajectory_msgs.msg import JointTrajectory
                msg_type = JointTrajectory
            
            # Use explicit QoS compatible with ros2_control ForwardCommandController
            # ForwardCommandController uses SystemDefaultsQoS which resolves to BEST_EFFORT
            cmd_qos = rclpy.qos.QoSProfile(
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                durability=rclpy.qos.DurabilityPolicy.VOLATILE,
                history=rclpy.qos.HistoryPolicy.KEEP_LAST,
                depth=10
            )
            self._dynamic_publishers[topic] = self.create_publisher(msg_type, topic, cmd_qos)
            self.get_logger().info(f"Created publisher for {topic} ({msg_type.__name__})")
            
        pub = self._dynamic_publishers[topic]
        
        # Construct message
        # Ensure joints are sorted by URDF order
        sorted_keys = list(joint_values.keys())
        if hasattr(self, '_joint_order_map') and self._joint_order_map:
            sorted_keys.sort(key=lambda x: self._joint_order_map.get(x, 9999))
        else:
            sorted_keys.sort() # Fallback to alphabetical if no URDF info

        if "JointTrajectoryController" in controller_type:
            from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
            msg = JointTrajectory()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.joint_names = sorted_keys
            point = JointTrajectoryPoint()
            point.positions = [joint_values[k] for k in sorted_keys]
            point.time_from_start.sec = 1
            point.time_from_start.nanosec = 0  # 1 second to reach target
            msg.points.append(point)
            pub.publish(msg)
            self._record_publish(topic)
        else:
            # Assume Float64MultiArray (ForwardCommandController)
            values = [joint_values[k] for k in sorted_keys]
            
            msg = Float64MultiArray()
            msg.data = values
            pub.publish(msg)
            self._record_publish(topic)

        self.get_logger().debug(f"Published command to {topic}: {joint_values}")

    def _joint_control_callback(self, joint_name, value):
        # Legacy callback, not used anymore
        pass

    def _ik_control_callback(self, position, wxyz):
        # Publish IK target
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = position[0]
        msg.pose.position.y = position[1]
        msg.pose.position.z = position[2]
        msg.pose.orientation.x = wxyz[1]
        msg.pose.orientation.y = wxyz[2]
        msg.pose.orientation.z = wxyz[3]
        msg.pose.orientation.w = wxyz[0]
        self._ik_pub.publish(msg)
        self._record_publish("/ik_target")

    def _ik_enable_callback(self, enabled, topic, service_name=None):
        if enabled:
            self._ik_enabled_topics.add(topic)
        else:
            self._ik_enabled_topics.discard(topic)
            
        if not service_name:
            # Find service
            service_names_and_types = self.get_service_names_and_types()
            candidates = []
            for name, types in service_names_and_types:
                if 'ik_enable' in name and 'std_srvs/srv/SetBool' in types:
                    candidates.append(name)
            
            if not candidates:
                self.get_logger().warn("No IK enable service found!")
                return

            selected_service = candidates[0]
            if len(candidates) > 1:
                topic_parts = set(topic.split('/'))
                best_score = -1
                for cand in candidates:
                    cand_parts = set(cand.split('/'))
                    score = len(topic_parts.intersection(cand_parts))
                    if score > best_score:
                        best_score = score
                        selected_service = cand
        else:
            selected_service = service_name
        
        self.get_logger().info(f"Calling IK service: {selected_service} with {enabled}")
        
        # Get or create cached client
        if selected_service not in self._service_clients:
            self._service_clients[selected_service] = self.create_client(SetBool, selected_service)
        
        client = self._service_clients[selected_service]
        if not client.service_is_ready():
            self.get_logger().warn(f"Service {selected_service} not ready yet")
            return
            
        req = SetBool.Request()
        req.data = enabled
        future = client.call_async(req)
        future.add_done_callback(lambda f: self._on_ik_service_done(f, selected_service))
    
    def _on_ik_service_done(self, future, service_name):
        try:
            result = future.result()
            self.get_logger().info(f"IK Service {service_name} result: {result.message}")
        except Exception as e:
            self.get_logger().error(f"IK Service {service_name} call failed: {e}")

    def _publish_twist_callback(self, topic, msg):
        if topic not in self._twist_publishers:
            self._twist_publishers[topic] = self.create_publisher(TwistStamped, topic, rclpy.qos.qos_profile_system_default)
            
        msg.header.stamp = self.get_clock().now().to_msg()
        self._twist_publishers[topic].publish(msg)
        self._record_publish(topic)

    def _joint_command_timer_callback(self):
        """Periodically publish joint commands for all enabled joint control groups."""
        start_time = time.time()
        self._joint_control.publish_enabled_commands()
        self._record_timing("joint_cmd_timer", (time.time() - start_time) * 1000)

    def _ik_update_callback(self):
        start_time = time.time()
        
        # Update controlled frame pose using cached transforms from TFVisualizer
        for widget in self._ik_widgets.values():
            frame = widget.get_selected_frame()
            if frame:
                # Use cached transform from TFVisualizer to avoid duplicate TF queries
                cached = self._tf_visualizer.get_cached_transform(frame)
                if cached:
                    pos, wxyz = cached
                    # Convert to [x,y,z,qx,qy,qz,qw] for tf_utils
                    # wxyz is w,x,y,z -> need qx,qy,qz,qw
                    pose_np = np.array([pos[0], pos[1], pos[2], wxyz[1], wxyz[2], wxyz[3], wxyz[0]])
                    widget.set_controlled_frame_pose(pose_np)
        
        self._record_timing("ik_update", (time.time() - start_time) * 1000)

    # -----------------------------------------------------------------
    # Controller manager error banner helpers
    # -----------------------------------------------------------------

    def _show_cm_error(self, message: str):
        """Display (or update) a persistent error banner in the Controller Manager folder."""
        text = f"**⚠ {message}**"
        if self._cm_error_markdown is not None:
            try:
                self._cm_error_markdown.content = text
                return
            except Exception:
                pass  # handle might have been removed; recreate below
        try:
            with self._controller_widget._folder:
                self._cm_error_markdown = self._server.gui.add_markdown(text)
        except Exception:
            pass

    def _clear_cm_error(self):
        """Remove the error banner if present."""
        if self._cm_error_markdown is not None:
            try:
                self._cm_error_markdown.remove()
            except Exception:
                pass
            self._cm_error_markdown = None

    def _record_cm_failure(self):
        """Record a controller manager poll failure and enter backoff if needed."""
        self._cm_consecutive_failures += 1
        if self._cm_consecutive_failures >= self._cm_max_failures and self._cm_healthy:
            self._cm_healthy = False
            self._cm_backoff_until = time.time() + self._cm_backoff_seconds
            # Try to fail over to another discovered CM before showing error
            if self._try_failover_cm():
                return  # successfully switched — reset and retry immediately
            self._show_cm_error(
                f"Controller manager not responding — retrying every "
                f"{self._cm_backoff_seconds:.0f}s"
            )
            self.get_logger().warn(
                f"Controller manager unhealthy after "
                f"{self._cm_consecutive_failures} consecutive failures, "
                f"backing off for {self._cm_backoff_seconds:.0f}s"
            )
        elif not self._cm_healthy:
            # Already unhealthy — extend backoff
            self._cm_backoff_until = time.time() + self._cm_backoff_seconds

    def _try_failover_cm(self) -> bool:
        """Try switching to another discovered CM namespace.

        Returns True if a different CM was selected (resets health state)."""
        candidates = [
            ns for ns in self._discovered_cm_namespaces
            if ns != self._current_cm_namespace
        ]
        # Prefer namespaced over root
        namespaced = [ns for ns in candidates if ns]
        pick = namespaced[0] if namespaced else (candidates[0] if candidates else None)
        if pick is None:
            return False
        self.get_logger().info(
            f"Failing over from CM '{self._current_cm_namespace}' to '{pick}'"
        )
        self._current_cm_namespace = pick
        self._cm_consecutive_failures = 0
        self._cm_healthy = True
        self._cm_backoff_until = 0.0
        self._clear_cm_error()
        return True

    def _record_cm_success(self):
        """Record a successful poll — resets failure tracking."""
        was_unhealthy = not self._cm_healthy
        self._cm_consecutive_failures = 0
        self._cm_healthy = True
        self._cm_backoff_until = 0.0
        if was_unhealthy:
            self._clear_cm_error()
            self.get_logger().info("Controller manager recovered")

    def _controller_poll_callback(self):
        start_time = time.time()
        
        # Update IK widget options here (4Hz is fine)
        frames = self._tf_visualizer.get_known_frames()
        
        # Find twist topics
        topic_names_and_types = self.get_topic_names_and_types()
        twist_topics = []
        for name, types in topic_names_and_types:
            if 'geometry_msgs/msg/TwistStamped' in types:
                twist_topics.append(name)
        
        for widget in self._ik_widgets.values():
            widget.update_options(frames, twist_topics)

        # Get current controller client
        if self._current_cm_namespace is None or self._current_cm_namespace not in self._controller_clients:
            self._record_timing("controller_poll", (time.time() - start_time) * 1000)
            return
        
        controller_client = self._controller_clients[self._current_cm_namespace]
        if not controller_client.is_available():
            self._record_timing("controller_poll", (time.time() - start_time) * 1000)
            return

        # Skip if a previous poll request is still in flight
        if self._poll_in_flight:
            # Safety timeout: if poll has been in flight too long, the CM
            # service is likely unresponsive (phantom/stale DDS entry).
            # Reset so we can try again (or fail over to another CM).
            elapsed = time.time() - self._poll_start_time
            if elapsed > 5.0:
                self.get_logger().warn(
                    f"Controller poll timed out after {elapsed:.1f}s "
                    f"(CM namespace: '{self._current_cm_namespace}')"
                )
                self._poll_in_flight = False
                self._pending_poll_results = {'controllers': None, 'hw': None}
                self._record_cm_failure()
            else:
                self._record_timing("controller_poll", (time.time() - start_time) * 1000)
                return

        # Backoff: skip polls while the CM is marked unhealthy
        if not self._cm_healthy and time.time() < self._cm_backoff_until:
            self._record_timing("controller_poll", (time.time() - start_time) * 1000)
            return

        self._poll_start_time = time.time()
        future_ctrl = controller_client.list_controllers()
        future_hw = controller_client.list_hardware_components()
        
        if future_ctrl and future_hw:
            self._poll_in_flight = True
            self._pending_poll_results = {'controllers': None, 'hw': None}
            future_ctrl.add_done_callback(self._on_list_controllers_done)
            future_hw.add_done_callback(self._on_list_hw_done)
        
        self._record_timing("controller_poll", (time.time() - start_time) * 1000)

    def _on_list_controllers_done(self, future):
        try:
            self._pending_poll_results['controllers'] = future.result()
            self._check_poll_complete()
        except Exception as e:
            now = time.time()
            if now - self._last_controller_warn_time > 10.0:
                self.get_logger().warn(f"Failed to list controllers: {e}")
                self._last_controller_warn_time = now
            self._pending_poll_results = {'controllers': None, 'hw': None}
            self._poll_in_flight = False
            self._record_cm_failure()

    def _on_list_hw_done(self, future):
        try:
            self._pending_poll_results['hw'] = future.result()
            self._check_poll_complete()
        except Exception as e:
            now = time.time()
            if now - self._last_controller_warn_time > 10.0:
                self.get_logger().warn(f"Failed to list hardware: {e}")
                self._last_controller_warn_time = now
            self._pending_poll_results = {'controllers': None, 'hw': None}
            self._poll_in_flight = False
            self._record_cm_failure()

    def _check_poll_complete(self):
        res_ctrl = self._pending_poll_results['controllers']
        res_hw = self._pending_poll_results['hw']
        
        if res_ctrl is not None and res_hw is not None:
            # Mark the controller manager as healthy on a successful poll
            self._record_cm_success()

            duration = time.time() - self._poll_start_time
            self._controller_widget.update_list(res_ctrl.controller, res_hw.component, duration)
            
            # Update Joint Control Groups
            controllers_info = {}
            all_topics = self.get_topic_names_and_types()
            
            for c in res_ctrl.controller:
                # Extract joints from claimed interfaces
                joints = set()
                # claimed_interfaces: ["joint1/position", ...]
                # required_command_interfaces: ["joint1/position", ...]
                # We prefer required_command_interfaces to know what we can control
                for iface in c.required_command_interfaces:
                    parts = iface.split('/')
                    if len(parts) >= 1:
                        joints.add(parts[0])
                
                if not joints:
                    continue
                    
                # Find candidate topics
                # Heuristic: /{controller_name}/...
                # or /{ns}/{controller_name}/...
                candidates = []
                default_topic = ""
                
                # Common patterns
                patterns = [
                    f"/{c.name}/commands",
                    f"/{c.name}/joint_trajectory",
                    f"/{self._current_cm_namespace}/{c.name}/commands" if self._current_cm_namespace else f"/{c.name}/commands",
                ]
                
                # Search in all topics
                for t, types in all_topics:
                    if f"/{c.name}/" in t or t.endswith(f"/{c.name}"):
                        candidates.append(t)
                
                # Try to pick a default
                for p in patterns:
                    if p in candidates:
                        default_topic = p
                        break
                
                if not default_topic and candidates:
                    default_topic = candidates[0]
                
                # Group by joints to avoid recreating UI on controller switch
                # Sort joints based on URDF order if available, else alphabetical
                if hasattr(self, '_joint_order_map') and self._joint_order_map:
                    sorted_joints = sorted(list(joints), key=lambda x: self._joint_order_map.get(x, 9999))
                else:
                    sorted_joints = sorted(list(joints))
                    
                group_key = ", ".join(sorted_joints)
                
                # Generate display name from controller name (like ControllerListWidget)
                group_name = c.name.split('_')[0]
                    
                if group_key not in controllers_info:
                    controllers_info[group_key] = {
                        'group_name': group_name,
                        'joints': sorted_joints,
                        'controllers': {}
                    }
                elif c.state == 'active':
                    # Update group name if this controller is active
                    controllers_info[group_key]['group_name'] = group_name
                
                controllers_info[group_key]['controllers'][c.name] = {
                    'type': c.type,
                    'state': c.state,
                    'topics': sorted(candidates),
                    'default_topic': default_topic
                }
            
            velocity_limits = getattr(self, '_joint_velocity_limits', {})
            self._joint_control.update_groups(controllers_info, self._joint_limits, velocity_limits)

            # Register publishers for active controllers (Legacy CommandPublisher usage)
            for c in res_ctrl.controller:
                if c.state == "active":
                    self._command_publisher.register_controller(c.name, c.type)
            
            # Reset
            self._pending_poll_results = {'controllers': None, 'hw': None}
            self._poll_in_flight = False

    def _switch_controller_callback(self, start, stop):
        self.get_logger().info(f"Switching controllers: start={start}, stop={stop}")
        
        if self._current_cm_namespace is None or self._current_cm_namespace not in self._controller_managers:
            self.get_logger().error("No controller manager available")
            return
        
        controller_manager = self._controller_managers[self._current_cm_namespace]
        future = controller_manager.switch_controllers(start, stop)
        if future:
            def _done_callback(f):
                try:
                    res = f.result()
                    if res.ok:
                        self.get_logger().info(f"Switch successful: start={start}, stop={stop}")
                    else:
                        self.get_logger().error(f"Switch failed: start={start}, stop={stop}")
                except Exception as e:
                    self.get_logger().error(f"Switch call failed: {e}")
            
            future.add_done_callback(_done_callback)


def main(args=None):
    rclpy.init(args=args)
    node = VisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
