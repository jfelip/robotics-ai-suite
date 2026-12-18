# Franka continuous gripper messages

`GripperState` reports total jaw width, an estimated total-width velocity, the
last commanded Franka grasp force, and adapter status.

The velocity is calculated from successive width samples; it is not measured
actuator velocity. `commanded_effort` is the force passed to
`libfranka::Gripper::grasp()` and is not measured force or motor torque. It is
zero while opening through `move()`.