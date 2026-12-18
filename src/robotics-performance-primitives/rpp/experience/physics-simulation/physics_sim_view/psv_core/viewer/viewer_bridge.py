# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""ROS side of the render-engine viewer: simulation data in, drag commands out."""

from dataclasses import replace
import time
from typing import Any, Callable, Dict, Optional, Sequence

from physics_sim_interfaces.msg import DragCommand, SimulationState, SimulationStatus
from psv_core.viewer.scene_data import CameraOverlay, ViewerSceneData
from rclpy.qos import QoSProfile, ReliabilityPolicy


_CAMERA_PERIOD = 0.1  # s between camera pose updates of the overlay
# A viewer frame longer than this waited for the display, for example the
# 1 Hz vblank of a blanked screen, and would hold the camera rendering back.
_BLOCKED_FRAME = 0.25  # s
_BACKOFF = (2.0, 16.0)  # s, first and longest wait after a blocked frame
# Stall-free time that ends the back-off: longer than a 1 Hz display takes to
# release the window's queued frames, so one fast frame does not end it.
_RECOVERED = 3.0  # s


def physics_namespace(state_topic: str) -> str:
    """Topic namespace of the physics node, from its simulation_state topic."""
    return state_topic.rsplit('/', 1)[0] if '/' in state_topic else ''


class ViewerBridge:
    """Feeds a render-engine viewer from the simulation and publishes its drags.

    The physics node pulls the dragged point with a spring while it receives
    active ``DragCommand`` messages, so a drag is re-sent every viewer frame and
    released with ``active=False``.

    Args:
        node: The render engine node.
        viewer: The backend viewer (``create_viewer`` of the render engine).
        state_topic: The physics node's simulation_state topic.
        rate: Viewer frames per second.
        cameras: Returns the simulated cameras; its argument asks for their poses.
    """

    def __init__(self, node: Any, viewer: Any, state_topic: str, rate: float,
                 cameras: Optional[Callable[[bool], Dict[str, CameraOverlay]]] = None) -> None:
        self._node = node
        self.viewer = viewer
        self._cameras = cameras
        self._next_cameras = 0.0
        namespace = physics_namespace(state_topic)
        node.create_subscription(SimulationStatus, f'{namespace}/simulation_status',
                                 self._on_status, QoSProfile(depth=1))
        self._drag_pub = node.create_publisher(
            DragCommand, f'{namespace}/drag_command',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.data = ViewerSceneData()
        self._period = 1.0 / max(rate, 1.0)
        self._next_frame = 0.0
        self._frames = 0
        self._backoff = 0.0
        self._clear_since: Optional[float] = None
        self._drag_sent = False

    @property
    def active(self) -> bool:
        """Whether the window is open."""
        return not self.viewer.closed

    def on_state(self, msg: SimulationState) -> None:
        """Keep the link poses, contacts and URDF files of a simulation state."""
        poses = self.data.link_poses
        for obj in msg.objects:
            if obj.urdf_path:
                self.data.urdf_paths[obj.name] = obj.urdf_path
            for link in obj.links:
                p, q = link.pose.position, link.pose.orientation
                poses[(obj.name, link.name)] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        self.data.contacts = list(msg.contacts)
        stamp = msg.header.stamp
        self.data.hud.sim_time = stamp.sec + stamp.nanosec * 1e-9

    def _on_status(self, msg: SimulationStatus) -> None:
        hud = self.data.hud
        hud.engine = msg.engine
        hud.timestep = msg.timestep
        hud.n_substeps = msg.n_substeps
        hud.paused = msg.paused
        hud.real_time_factor = msg.real_time_factor if not msg.paused else 0.0
        hud.step_rate = msg.step_rate
        self.data.static_bodies = set(msg.static_bodies)

    def update_if_due(self, camera_rate: Optional[float]) -> Optional[float]:
        """Draw a frame when one is due and publish the drag.

        Frames that block on the display, as on a blanked screen, are spaced
        out so the cameras, drawn in the same loop, keep their rate.

        Args:
            camera_rate: Camera frames per second, for the display.

        Returns:
            The frame time in milliseconds, or None when no frame was due.
        """
        now = time.perf_counter()
        if not self.active or now < self._next_frame:
            return None
        self._next_frame = max(self._next_frame + self._period, now)
        self.data.hud.camera_rate = camera_rate
        self._refresh_cameras(now)
        try:
            self.viewer.frame(self.data)
        except Exception as e:  # the viewer must never stop the camera rendering
            self._node.get_logger().error(f'Viewer failed and is closed; cameras keep '
                                          f'rendering: {e}')
            self.close()
            return None
        self._publish_drag(self.viewer.drag)
        end = time.perf_counter()
        self._pace(now, end)
        return (end - now) * 1000.0

    def _pace(self, start: float, end: float) -> None:
        """Back off after frames that blocked on the display."""
        self._frames += 1
        if end - start > _BLOCKED_FRAME and self._frames > 1:
            if not self._backoff:
                self._node.get_logger().warn(
                    f'Viewer frames block for {end - start:.2f} s (display off?); drawing '
                    f'them less often so the cameras keep their rate')
            self._backoff = min(max(2.0 * self._backoff, _BACKOFF[0]), _BACKOFF[1])
            self._next_frame = end + self._backoff
            self._clear_since = None
        elif self._backoff:
            if self._clear_since is None:
                self._clear_since = start
            elif end - self._clear_since >= _RECOVERED:
                self._backoff = 0.0
                self._clear_since = None
                self._node.get_logger().info('Viewer frames no longer block; full rate')

    def _refresh_cameras(self, now: float) -> None:
        """Read the cameras the frame shows.

        Camera poses can come from TF; 10 Hz follows a wrist camera without a
        TF lookup for every camera on every viewer frame, so they are read only
        for the camera overlay. A selected camera view shows the last image
        every frame, with the last poses. The camera list is read once, so the
        views can be cycled with the overlay off.
        """
        if self._cameras is None:
            return
        poses = bool(getattr(self.viewer, 'show_cameras', False)) and now >= self._next_cameras
        viewing = getattr(self.viewer, 'view_name', None) is not None
        if not (poses or viewing or not self.data.cameras):
            return
        cameras = self._cameras(poses)
        if poses:
            self._next_cameras = now + _CAMERA_PERIOD
        else:
            last = self.data.cameras
            cameras = {name: replace(camera, pose=last[name].pose) if name in last else camera
                       for name, camera in cameras.items()}
        self.data.cameras = cameras

    def _publish_drag(self, drag: Any) -> None:
        if drag is None and not self._drag_sent:
            return
        msg = DragCommand()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.active = drag is not None
        if drag is not None:
            msg.body = drag.body
            msg.link = drag.link
            msg.anchor.x, msg.anchor.y, msg.anchor.z = (float(v) for v in drag.anchor_local)
            msg.target.x, msg.target.y, msg.target.z = (float(v) for v in drag.target)
            msg.stiffness_scale = float(self.viewer.stiffness_scale)
        self._drag_pub.publish(msg)
        self._drag_sent = drag is not None

    def close(self) -> None:
        """Release any drag and close the window."""
        try:
            if self.active:
                self.viewer.close()
        finally:
            self.viewer.closed = True
        if self._drag_sent:
            self._publish_drag(None)


def create_viewer_bridge(node: Any, engine: Any, state_topic: str, rate: float,
                         size: Sequence[int], eye: Sequence[float], target: Sequence[float],
                         show_contacts: bool, show_collisions: bool, show_cameras: bool,
                         cameras: Optional[Callable[[bool], Dict[str, CameraOverlay]]] = None
                         ) -> Optional[ViewerBridge]:
    """Open the viewer of a render engine; None when the backend or the display has none."""
    logger = node.get_logger()
    try:
        viewer = engine.create_viewer(width=int(size[0]), height=int(size[1]),
                                      eye=tuple(eye), target=tuple(target),
                                      show_contacts=show_contacts,
                                      show_collisions=show_collisions,
                                      show_cameras=show_cameras)
    except Exception as e:  # window creation fails without a display or a present queue
        logger.error(f'Could not open the viewer window, running headless: {e}')
        return None
    if viewer is None:
        logger.warn('The render backend has no interactive viewer; show_gui is ignored and '
                    'the render engine runs headless (debug_gui opens the physics window)')
        return None
    logger.info(f'Viewer window open ({int(size[0])}x{int(size[1])}, {rate:.0f} Hz)')
    return ViewerBridge(node, viewer, state_topic, rate, cameras)
