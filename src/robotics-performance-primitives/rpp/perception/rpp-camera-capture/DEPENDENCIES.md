# Dependencies

| Dependency         | Source / Version            | Purpose                                         |
| ------------------ | --------------------------- | ----------------------------------------------- |
| ROS 2 Jazzy        | `rclcpp`, `rcl_interfaces`, `sensor_msgs`, `geometry_msgs`, `tf2`, `tf2_ros`, `launch`, `launch_ros` | ROS 2 node, image/info messages, TF, and launch |
| `librealsense2`    | ROS 2 Jazzy / RealSense SDK 2.x | USB RealSense camera enumeration and capture    |
| `rpp_camera_msgs`  | RPP workspace (`rpp/infra/camera-shm`) | Shared-memory region/frame ROS 2 messages       |
| `rpp_camera_shm`   | RPP workspace (`rpp/infra/camera-shm`) | Host-local memfd shared-memory ring transport   |
