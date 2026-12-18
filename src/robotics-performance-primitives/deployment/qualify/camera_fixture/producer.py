# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0
"""Synthetic camera SHM wire producer: no devices, ROS image payloads or GPU APIs."""

import array
import json
import mmap
import os
from pathlib import Path
import socket
import struct
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from rpp_camera_msgs.msg import SharedMemoryFrame, SharedMemoryRegion
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import SetBool, Trigger
from tf2_ros import StaticTransformBroadcaster

from patterns import CAMERAS, FOCAL, HEIGHT, PADDING, REFERENCE, SLOTS, WIDTH, packed_payload


class Ring:
    """Serve exactly the production 24-byte handshake and one memfd."""

    def __init__(self, path: Path, camera: int, revision: int, depth: bool):
        self.path = path
        self.camera = camera
        self.depth = depth
        self.stride = WIDTH * (2 if depth else 4) + PADDING
        self.slot_size = self.stride * HEIGHT
        self.fd = os.memfd_create(path.name, os.MFD_CLOEXEC)
        os.ftruncate(self.fd, self.slot_size * SLOTS)
        self.memory = mmap.mmap(self.fd, self.slot_size * SLOTS)
        self.fill(revision)
        self.stop = threading.Event()
        self.transfers = 0
        self.error = ""
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        path.unlink(missing_ok=True)
        self.server.bind(str(path))
        path.chmod(0o600)
        self.server.listen(16)
        self.server.settimeout(0.2)
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def fill(self, revision: int) -> None:
        for slot in range(SLOTS):
            begin = slot * self.slot_size
            self.memory[begin:begin + self.slot_size] = packed_payload(
                self.camera, revision, slot, self.depth,
            )

    def serve(self) -> None:
        try:
            while not self.stop.is_set():
                try:
                    peer, _ = self.server.accept()
                except socket.timeout:
                    continue
                with peer:
                    peer.settimeout(1.0)
                    payload = struct.pack("<IIQII", 0x554D4653, 1,
                                          self.slot_size * SLOTS, SLOTS, self.slot_size)
                    sent = peer.sendmsg(
                        [payload], [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", [self.fd]))],
                    )
                    if sent != len(payload):
                        raise RuntimeError(f"Short FD handshake: {sent}")
                    self.transfers += 1
        except (OSError, RuntimeError) as error:
            self.error = str(error)

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError("FD server did not stop")
        self.server.close()
        self.path.unlink(missing_ok=True)
        self.memory.close()
        os.close(self.fd)


class Producer(Node):
    def __init__(self, calibrated=False, cameras=CAMERAS):
        super().__init__("synthetic_cameras")
        state = Path("/state/generation")
        self.generation = int(state.read_text()) + 1 if state.exists() else 1
        state.write_text(str(self.generation))
        self.revision = self.generation * 10
        self.streaming = True
        self.stale = False
        self.invalid = False
        self.wrong_region = False
        self.calibrated = calibrated
        self.cameras = cameras
        self.sequence = 0
        self.rings = {}
        self.frame_publishers = {}
        self.infos = {}
        self.broadcaster = StaticTransformBroadcaster(self)
        transforms = []
        region_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for index, camera in enumerate(self.cameras):
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = f"{camera}_link" if calibrated else REFERENCE
            transform.child_frame_id = f"{camera}_color_optical_frame"
            transform.transform.translation.x = 0.0 if calibrated else index * 0.02
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
            self.infos[camera] = self.create_publisher(
                CameraInfo, f"/{camera}/color/camera_info", qos_profile_sensor_data,
            )
            for depth, suffix in ((False, "color"), (True, "aligned_depth_to_color")):
                ring = Ring(Path(f"/run/rpp/camera_shm/{camera}_{suffix}.sock"),
                            index, self.revision, depth)
                topic = f"/{camera}/{suffix}"
                region = SharedMemoryRegion(
                    region_id=topic, n_slots=SLOTS, slot_size=ring.slot_size,
                    width=WIDTH, height=HEIGHT, stride=ring.stride,
                    pixel_format="mono16" if depth else "bgra8", stream_type=int(depth),
                    socket_path=str(ring.path),
                )
                region.header.frame_id = transform.child_frame_id
                publisher = self.create_publisher(SharedMemoryRegion, topic + "/shm/region", region_qos)
                publisher.publish(region)
                self.frame_publishers[(camera, depth)] = (
                    publisher,
                    self.create_publisher(SharedMemoryFrame, topic + "/shm/frame", qos_profile_sensor_data),
                )
                self.rings[(camera, depth)] = ring
        self.broadcaster.sendTransform(transforms)
        self.transforms = transforms
        self.create_service(Trigger, "/fixture/status", self.status)
        self.create_service(Trigger, "/fixture/mutate", self.mutate)
        self.create_service(Trigger, "/fixture/shift_tf", self.shift_tf)
        for field in ("streaming", "stale", "invalid", "wrong_region"):
            self.create_service(SetBool, f"/fixture/{field}", self.toggle(field))
        self.create_timer(0.1, self.publish)

    def toggle(self, field):
        def callback(request, response):
            setattr(self, field, request.data)
            response.success = True
            response.message = f"{field}={request.data}"
            return response
        return callback

    def status(self, request, response):
        errors = [ring.error for ring in self.rings.values() if ring.error]
        response.success = not errors
        response.message = json.dumps({
            "generation": self.generation, "revision": self.revision,
            "transfers": {f"{camera}:{depth}": ring.transfers
                          for (camera, depth), ring in self.rings.items()},
            "errors": errors,
            "ipc_namespace": os.readlink("/proc/self/ns/ipc"),
            "pid_namespace": os.readlink("/proc/self/ns/pid"),
            "uid": os.getuid(),
            "socket_modes": [oct(ring.path.stat().st_mode & 0o777) for ring in self.rings.values()],
            "memfd_inodes": {f"{camera}:{depth}": os.fstat(ring.fd).st_ino
                             for (camera, depth), ring in self.rings.items()},
        })
        return response

    def mutate(self, request, response):
        self.revision += 1
        for ring in self.rings.values():
            ring.fill(self.revision)
        response.success = True
        response.message = str(self.revision)
        return response

    def shift_tf(self, request, response):
        for index, transform in enumerate(self.transforms):
            transform.transform.translation.x = index * 0.02 + 0.05
            transform.header.stamp = self.get_clock().now().to_msg()
        self.broadcaster.sendTransform(self.transforms)
        response.success = True
        response.message = "Synthetic camera TF shifted by 0.05 m"
        return response

    def publish(self):
        if not self.streaming:
            return
        now = self.get_clock().now()
        stamp = now.to_msg()
        if self.stale:
            stamp.sec -= 3
        self.sequence += 1
        sequence = self.revision * 10000 + self.sequence % 10000
        for camera in self.cameras:
            info = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model="plumb_bob")
            info.header.stamp = stamp
            info.header.frame_id = f"{camera}_color_optical_frame"
            info.k = [FOCAL, 0., WIDTH / 2, 0., FOCAL, HEIGHT / 2, 0., 0., 1.]
            info.p = [FOCAL, 0., WIDTH / 2, 0., 0., FOCAL, HEIGHT / 2, 0., 0., 0., 1., 0.]
            info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            self.infos[camera].publish(info)
            for depth, suffix in ((False, "color"), (True, "aligned_depth_to_color")):
                frame = SharedMemoryFrame(
                    region_id=f"/{camera}/{suffix}" + ("/wrong-generation" if self.wrong_region else ""),
                    slot_index=SLOTS + 1 if self.invalid else sequence % SLOTS,
                    frame_seq=sequence,
                )
                frame.header = info.header
                frame.hw_stamp = stamp
                self.frame_publishers[(camera, depth)][1].publish(frame)

    def close(self):
        for ring in self.rings.values():
            ring.close()


def main():
    rclpy.init()
    producer = Producer()
    try:
        rclpy.spin(producer)
    except KeyboardInterrupt:
        pass
    finally:
        producer.close()
        producer.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
