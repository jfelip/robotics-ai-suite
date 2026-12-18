# Camera shared-memory messages

`rpp_camera_msgs/msg/SharedMemoryRegion` and
`rpp_camera_msgs/msg/SharedMemoryFrame` describe host-local image rings, independent
of whether capture uses USB, GMSL, simulation or another source. This package
depends only on ROS interface generation, `std_msgs` and `builtin_interfaces`.
It contains no camera SDK, GPU runtime or transport implementation.

The field names, types and order are unchanged from the original descriptors.
`rpp_camera_shm` implements the existing memfd/AF_UNIX protocol.

## Contract

Keep topic names, frame IDs, pixel encodings, depth units, QoS and the 24-byte FD
handshake consistent across producers and consumers. Descriptor-only rosbag
recordings do not contain pixels or a persistent shared-memory allocation and are
not image replay sources.
