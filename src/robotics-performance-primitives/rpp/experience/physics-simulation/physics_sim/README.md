# ROS physics sim

- Author: Javier Felip Leon
- Contact: javier.felip.leon@intel.com


### 1. Overview
Generic package to provide abstraction to physics simulation capabilities through a ROS node. The main functionality
is to add/remove physics bodies (described by a URDF) to a world representation and publish the state of the world as 
it evolves over time. The state of the world consists of a TF frame for each body, and a joint state message for those 
bodies that consist of multiple links.

Motor simulation must be provided by the physics engine. This is done through control interfaces to actuate the
motorized joints of existing bodies. For each actuated jointed body three control, topics (position, velocity and 
torque) must be provided.

When a simulator is used with `ros2_control`, these command and state topics are simulator transport only. They must
be placed below an explicit simulator namespace, for example `/physics_sim/<robot>/<group>/...`, and consumed by the
configured `ros2_control` hardware plugin. The simulator must not replace the `joint_state_broadcaster` or sensor
broadcasters: public joint-state and sensor topics are owned by `ros2_control`, just as they are for real hardware.
Controller names, the controller-manager namespace, and controller configuration should remain unchanged between
real and simulated bringup.

Contact-based sensors are often implemented by the physics engine as well, for example force-torque sensors, tactile 
sensors. Support for other sensors (cameras, LiDAR, RADAR, audio) is not mandatory and can be implemented externally. 
For example, photorealistic camera sensors can be implemented using a physically based rendering engine that obtains 
the world state description from the combination of TF and joint states published by the physics engine. 

## Provider packages

The `physics_sim` package contains the ROS 2 contract, `ros2_control` transport
interfaces, shared URDF utilities, and provider-neutral launch/test support. It
does not contain simulator SDK dependencies. Install the provider package for
the engine selected at runtime:

| Provider package | Engine | Where it lives |
|---|---|---|
| `physics_sim_pybullet` | PyBullet | This repository (`physics_sim_pybullet/`) |
| `physics_sim_mujoco` | MuJoCo | External repository |
| `physics_sim_gazebo` + `physics_sim_gazebo_py` | Gazebo Harmonic | External repository |
| `physics_sim_superdex` | SuperDex | External repository |
| `physics_sim_genesis` | Genesis | External repository |
| `physics_sim_maniskill` | ManiSkill/SAPIEN | External repository |

Providers register through the `physics_sim.providers` entry-point group. The
core node discovers them without importing every simulator. A provider may be
implemented in Python, C++, or as a separate process, provided it satisfies
the documented ROS 2 and `ros2_control` contracts. Import providers directly
from their own packages (`physics_sim_pybullet` or `physics_sim_mujoco`).

Run the core node with the default PyBullet provider and spawn the example scene:

```shell
ros2 launch physics_sim ros_physics_engine.launch.py \
  gui:=false sim_config_file:=$(ros2 pkg prefix physics_sim)/share/physics_sim/config/example_scene.yaml
```

All arguments have defaults: `paused:=false`, `gui:=true`, `timestep:=0.004`, `n_substeps:=1`,
`body_state_rate:=250.0`, `spin_calls_per_step:=3`,
`physics_engine:=pybullet`, `sim_prefix:=physics_sim` and `sim_config_file:=""`. A nonempty scene
path starts BodySpawner; otherwise the world starts empty. `physics_engine:=gazebo` is refused here;
the Gazebo provider is launched from its own package.

The core depends on `physics_sim_interfaces`, not on a specific viewer. A renderer consumes
`physics_sim_interfaces/msg/SimulationState` and the scene configuration to generate images.
The included `physics_sim_view` renderer is one implementation, not a core dependency.

The package also installs `simulation_to_colliders_node.py`, which mirrors static objects from
`physics_sim_interfaces/msg/SimulationState` onto `policy_execution_guardrails_msgs` collision
services (`~/add_collision` and `~/remove_collision`) for simulated IK safety filtering.

Do not add simulator dependencies to the core `requirements.txt`; add them to the selected provider
package instead.

Provider CI should use isolated jobs. The contract job installs no simulator
SDKs and runs provider-discovery/interface tests only. Each provider job
installs one provider and sets `PHYSICS_SIM_PROVIDER` before running its
backend and ROS graph tests. This prevents an unavailable or ABI-incompatible
simulator from blocking the core contract or unrelated providers.

For Gazebo agent bodies, set `hold_initial_pose: true` in the body's
`custom_options` to keep its declared `joint_values` until an external joint
command arrives. The Gazebo backend also reapplies those declared joint values
when the simulation reset service is called. This is useful for articulated
robots whose passive dynamics would otherwise make the arm fall before a
controller starts publishing.

### Gazebo camera frame adaptation (external Gazebo provider)

Native Gazebo RGB-D sensors are injected by the Gazebo backend with the SDF
pose `0 0 0 0 -1.5707963267948966 1.5707963267948966` (roll, pitch, yaw).
This is a Gazebo-only adaptation; the source URDF and other viewers are not
modified.

The adaptation is required because the camera frame conventions differ:

* Gazebo camera sensors use local `+X` as the viewing direction.
* ROS optical frames use local `+Z` as the viewing direction, with `+X` to the
  right and `+Y` down in the image.

The `-90` degree pitch maps the Gazebo viewing axis to the ROS optical viewing
axis. The additional `+90` degree yaw corrects the image roll. Applying both
rotations is necessary for the camera to point toward the scene with the
expected ROS image orientation.


### 2. Usage
An example simulation scene is provided as part of this package. It consists of an actuated 7-DoF test arm in
front of a table with some example objects on top. You can examine the example .yaml configuration file in ./config
that contains static bodies, dynamic bodies, and an actuated jointed body.

The engine launch file can start BodySpawner using `sim_config_file` as shown above. The separate
body-spawner launch remains available for an already running engine:

```shell
ros2 launch physics_sim ros_physics_engine.launch.py physics_engine:=pybullet sim_prefix:=physics_sim \
  paused:=false gui:=false timestep:=0.001 n_substeps:=1

ros2 launch physics_sim body_spawner.launch.py sim_prefix:=physics_sim \
  config_file:=$(ros2 pkg prefix physics_sim)/share/physics_sim/config/example_scene.yaml
```


### 3. Nodes
#### 3.1. PhysicsSimulation.py
Node that provides phyisics engine abstraction. Allows the spawning of bodies into the physics simulation world and
provides interfaces to add, remove, control and measure their state. It also provides sensor simulation. The 
underlying physics engine can be selected and configured through the node parameters.

##### 3.1.1. Parameters
###### Name, type, default, description
* ~name (str, default: physics_sim_ros)
  * Name of the physics engine ROS2 node. Will be used as a namespace for all topics and services.
    `ros_physics_engine.launch.py` sets it to `sim_prefix`.

* ~gui (bool, default: true)
  * True: show the engine's debug visualization (PyBullet window). The robot launch files set it from
    `debug_gui`; the interactive simulator viewer is the render engine's window (`show_gui`).
  * False: run headless w/o visualization

* ~timestep (float, default: 0.004)
  * Simulation integration timestep in seconds. Bigger timesteps provide faster but more imprecise simulation. Smaller 
    timesteps yield more accurate simulations but run slower and might not achieve realtime rates.

* ~cmd_timeout (float, default: 0.1)
  * Defines the maximum time that a received command will be applied for. If no further commands are received after 
    **~cmd_timeout** seconds have elapsed from the last received control command the joints will be stopped. This 
    behavior mimics what real robot hardware tends to do for safety reasons. Controllers expect a steady stream of 
    commands to guarantee that the controlling program is alive.

* ~use_sim_time (bool, default: true)
  * True: the node will use and publish simulated time to the /clock topic
  * False: the node will use system's wall clock as the source for node.get_clock().now() and not publish
    simulated clock to the /clock topic

* ~paused (bool, default: false)
  * True: Simulation starts paused. Call the "~unpause" service to advance the simulation.
  * False: Simulation starts running as soon as the physics engine is loaded. Call the "~pause" service to pause 
    the simulation.

* ~physics_engine (str, default: pybullet)
  * Name of the provider to load. Providers register under the `physics_sim.providers` entry-point group.
    The provider in this repository is `pybullet`; the others are listed in the provider table above.

* ~n_substeps (int, default: 1)
  * Number of engine substeps passed to the provider with each simulation step.

* ~body_state_rate (float, default: 250.0)
  * Publish rate in Hz of each body's pose and TF. Lower rates leave more of each physics step for the physics.

* ~spin_calls_per_step (int, default: 3)
  * ROS callbacks processed in each physics step. Each call costs a fixed share of the step.

* ~max_catch_up (float, default: 0.05)
  * Most simulated time, in seconds, by which the loop may trail wall time and still repay it. The loop
    takes the steps that are due, up to `max_steps_per_loop` per iteration, and publishes once per
    iteration. A longer lag is logged, and the clock is re-anchored to wall time, so a stall does not turn
    into a fast-forward. The real-time factor in the status stays at 1.0 under external control while the
    step cost fits in the timestep.

* ~max_steps_per_loop (int, default: 2)
  * Most physics steps one loop iteration takes. The clock advances by at most this many timesteps
    between two publications, which is the update period that ros2_control controllers on simulation
    time see. The FR3 velocity shaping trips above 20 ms, so keep `max_steps_per_loop * timestep` well
    below that. A lag is repaid over the following iterations.

* ~drag_stiffness (float, default: 200.0)
  * Spring of viewer drags, as acceleration per metre of stretch [1/s^2]. The force at the grabbed point is
    `mass * stiffness * stretch`, critically damped, where the mass is the dragged link and every link below it.

* ~drag_max_accel (float, default: 30.0)
  * Bound on the drag force divided by the dragged mass [m/s^2].

* ~drag_timeout (float, default: 0.5)
  * Wall time without a drag command after which the drag is released [s].

* ~drag_gravity_compensation (bool, default: true)
  * Add the weight of the dragged mass to the drag force, so a lifted body does not sag below the cursor.

* ~status_rate (float, default: 2.0)
  * Rate of the `~simulation_status` topic [Hz].

##### 3.1.2. Topics
###### Subscribed
For each motorized group "group_name" of each body "body_name" the physics engine spawns three topics, one for each 
control type (position, velocity and torque). Note that the simulated controllers expect commands to be received with
a configurable rate (see the **~cmd_timeout** parameter).
 * ~/body_name/group_name/joint_pos_cmd [std_msgs/Float64MultiArray](https://github.com/ros2/common_interfaces/blob/galactic/std_msgs/msg/Float64MultiArray.msg)
   * Position command (in radians) for the joints that belong to the "group_name", and "body_name".
 * ~/body_name/group_name/joint_vel_cmd [std_msgs/Float64MultiArray](https://github.com/ros2/common_interfaces/blob/galactic/std_msgs/msg/Float64MultiArray.msg)
   * Velocity command (in rad/s) for the joints that belong to the "group_name", and "body_name".
 * ~/body_name/group_name/joint_eff_cmd [std_msgs/Float64MultiArray](https://github.com/ros2/common_interfaces/blob/galactic/std_msgs/msg/Float64MultiArray.msg)
   * Effort or joint torque command (in N/m) for the joints that belong to the "group_name", and "body_name".

For `ros2_control` simulation, configure the hardware transport topics with the simulator namespace. The topic-based
hardware plugin reads these transport topics and exports joint state/command interfaces to `controller_manager`; it does
not publish the public `joint_states` topic itself. A missing or stale simulator state causes the hardware read operation
to report an error instead of silently keeping old state.

Force/torque sensors follow the same boundary. Declare a sensor inside the `ros2_control` system with state interfaces
`force.x`, `force.y`, `force.z`, `torque.x`, `torque.y`, and `torque.z`, plus a `wrench_topic` parameter pointing to the
simulator transport topic. The hardware plugin exports those sensor interfaces to `controller_manager`; the configured
sensor broadcaster owns the public sensor topic.

Commands must be received for all joints of a group at once, command messages need to have the same number of elements 
than the number of joints for the controlled group. The joint commanded by each element is defined by the joint 
indices specified in the definition of joint groups. For example the following definition (extracted from 
config/example_scene.yaml) spawns three topics to control the 7-DoF arm.

```yaml 
joint_groups: { arm: [ 0, 1, 2, 3, 4, 5, 6 ] }
```

* ~drag_command [physics_sim_interfaces/DragCommand](../physics_sim_interfaces/msg/DragCommand.msg)
  * Viewer drag: pulls a point of a link (in the link frame of `SimulationState`) toward a world target with a
    spring force applied on every step. A command with `active: false`, or no command for `~drag_timeout`,
    releases it. Bodies that are fixed and have no joints are ignored; the links of a fixed robot can be
    dragged, against their controllers. Needs a provider with `apply_external_force` (PyBullet).

Support for single joint commands is not implemented. This behavior can be achieved by defining one joint group for 
each joint that the jointed actuated body has. This can be achieved as follows, though it is not recommended for
efficiency reasons.

```yaml 
joint_groups: { joint_0: [0], joint_1: [1], joint_2: [2], joint_3: [3] }
```

###### Published
* ~sim_time [rosgraph_msgs/Clock](https://github.com/ros2/rcl_interfaces/blob/master/rosgraph_msgs/msg/Clock.msg)
  * Topic where the simulated clock is published. `ros_physics_engine.launch.py` remaps it to the absolute name
    "/clock", so ROS2 nodes that have "use_sim_time" parameter set to true use it as their clock
    source for get_clock().now() calls. It is not published when the provider owns the simulation clock (Gazebo).
* ~simulation_state [physics_sim_interfaces/SimulationState](../physics_sim_interfaces/msg/SimulationState.msg)
  * World state (bodies, link visuals and contacts) published at up to 30 Hz. Any viewer or renderer can
    subscribe through this neutral interface.
* ~simulation_status [physics_sim_interfaces/SimulationStatus](../physics_sim_interfaces/msg/SimulationStatus.msg)
  * Simulation time, real-time factor, timestep, substeps, step rate, pause state and the bodies that cannot be
    dragged, at `~status_rate`, also while paused.
* ~debug_markers [visualization_msgs/MarkerArray](https://github.com/ros2/common_interfaces/blob/master/visualization_msgs/msg/MarkerArray.msg)
  *  This topic is used to publish visualization debug info from the physics engine.  
* /tf
  * A tf frame is published for each element in the physics world. For jointed bodies only the frame for the root
    link is published. The remaining frames are supposed to be published by "robot_state_publisher" nodes that are
    subscribed to each jointed body "joint_states" topic.
* ~/body_name/joint_states [sensor_msgs/JointState](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/JointState.msg)
  * For every jointed body, the simulator publishes its joint state in a separate topic.
* ~/body_name/sensor_name/ft_sensor_name [geometry_msgs/WrenchStamped](https://github.com/ros2/common_interfaces/blob/master/geometry_msgs/msg/WrenchStamped.msg)
  * For every force-torque sensor, the simulator publishes the sensor readings in a separate topic.
    A sensor entry in the scene file can set an absolute `topic` to publish under another name,
    e.g. the topic of the real robot's state broadcaster.
  
* Each camera sensor attached to a body publishes the following topics:
  * ~/body_name/camera_sensor_name/camera_info [sensor_msgs/CameraInfo](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/CameraInfo.msg)
  * ~/body_name/camera_sensor_name/image_color [sensor_msgs/Image](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/Image.msg)
  * ~/body_name/camera_sensor_name/image_depth [sensor_msgs/Image](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/Image.msg)
  * ~/body_name/camera_sensor_name/image_segmented [sensor_msgs/Image](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/Image.msg)
  * ~/body_name/camera_sensor_name/image_depth_colorized [sensor_msgs/Image](https://github.com/ros2/common_interfaces/blob/master/sensor_msgs/msg/Image.msg)


##### 3.1.3. Services
###### Provided
* ~add_body [physics_sim/AddBody](srv/AddBody.srv)
  * Adds a body to the physics world. Returns the added body_id. See the message description for usage details.
* ~remove_body [physics_sim/RemoveBody](srv/RemoveBody.srv)
  * Remove a body from the physics world with the specified body_id.
* ~attach_body [physics_sim/AttachBody](srv/AttachBody.srv)
  * Rigidly attach a child body (or one of its links) to a parent body link with a fixed constraint, keeping
    their current relative pose (e.g. a gripper latching an object). Bodies and links are given by name.
    Optionally disables collisions between the child and the parent link subtree while attached. PyBullet only.
* ~detach_body [physics_sim/DetachBody](srv/DetachBody.srv)
  * Remove the attachment of a child body and restore its collisions. Succeeds with `not attached` if there was none.

PyBullet body option (scene `custom_options`): `velocity_command_mode: integrated_position` tracks joint velocity
commands with a position target integrated from them plus velocity feedforward. Plain `VELOCITY_CONTROL` motors lag
under heavy payloads, which leaves a steady error in Cartesian loops.

PyBullet body option (scene `custom_options`): `effort_command_mode` selects how `joint_eff_cmd` torques act.

| Mode               | Behaviour                                                                     |
| ------------------ | ----------------------------------------------------------------------------- |
| `torque` (default) | Applies the torque directly each physics step.                                |
| `admittance`       | A force-capped position motor tracks a reference integrated from the torque.  |

Explicit torques are unstable on light joints, such as the FR3 wrist, when a joint impedance controller acts on
joint states a few milliseconds old. In `admittance` mode the reference integrates the torque through the joint
inertia plus a rotor armature, and a critically damped spring at `feedback_frequency` pulls it back to the
measured joint. Higher values release a contact faster but cut the delay margin of the impedance loop. The
motor carries gravity, and its cap is `|torque| + |gravity| + torque_margin * effort_limit`.
A joint in contact pushes with at most that cap, which is more than the commanded torque, and stops pushing once
the commanded torque is gone. The reported joint effort is the motor torque, gravity included. With
`effort_gravity_compensation: true` the command is taken as the torque on top of gravity. Override the defaults
with an `admittance` mapping:

| Key                  | Default | Meaning                                                     |
| -------------------- | ------- | ----------------------------------------------------------- |
| `armature`           | 0.1     | Rotor inertia added to each joint's own inertia [kg m^2]    |
| `max_reference_lead` | 0.2     | Largest lead of the reference over the joint [rad]          |
| `torque_margin`      | 0.1     | Motor headroom, as a fraction of the effort limit           |
| `position_gain`      | 0.1     | PyBullet position-motor gain (dimensionless)                |
| `velocity_gain`      | 1.0     | PyBullet velocity-motor gain (dimensionless)                |
| `feedback_frequency` | 20.0    | Pull of the reference back to the joint [rad/s], 0 for none |

```yaml
custom_options: {effort_gravity_compensation: true, effort_command_mode: admittance,
                 admittance: {armature: 0.1}}
```

* ~set_body_joints [physics_sim/SetBodyJoints](srv/SetBodyJoints.srv)
  * Set the joint angles of a body to the desired values. See the message description for usage details.
* ~set_body_pose [physics_sim/SetBodyPose](srv/SetBodyPose.srv)
  * Set the pose of a body by name, with position and orientation, at rest. The pose is the world
    pose of the body's base link frame, as `simulation_state` publishes it, not of its centre of
    mass (scene `pos` and `add_body` place the centre of mass).
* ~build [std_srvs/Trigger](https://github.com/ros2/common_interfaces/blob/master/std_srvs/srv/Trigger.srv)
  * Build the simulation after the bodies are added. `BodySpawner` calls it after the last AddBody request.
* ~reset [std_srvs/Empty](https://github.com/ros2/common_interfaces/blob/master/std_srvs/srv/Empty.srv)
  * Reset the simulation to its initial state.
* ~set_camera [physics_sim/SetCamera](srv/SetCamera.srv)
  * Set the debug visualization camera to a specific position and viewing direction.
* ~pause [std_srv/Empty](https://github.com/ros2/common_interfaces/blob/master/std_srvs/srv/Empty.srv)
  * Pause simulation, note that the /clock is stopped as well, if it is used by other nodes as the simulated clock
    it can cause them to stop working.
* ~unpause [std_srv/Empty](https://github.com/ros2/common_interfaces/blob/master/std_srvs/srv/Empty.srv)
  * Resume simulation.


#### 3.2. BodySpawner
This node reads configuration files in .yaml format that describes different rigid bodies and performs a sequence
of AddBody calls to the desired physics simulation node to spawn the described bodies with the specified configuration.
It is started by `launch/body_spawner.launch.py`, which requires `sim_prefix` and `config_file`. The launch file sets
the service names from `sim_prefix` (`/<sim_prefix>/add_body`, `/<sim_prefix>/set_camera`,
`/<sim_prefix>/set_body_joints` and `/<sim_prefix>/build`).

##### 3.2.1. Parameters
* ~config_file (str, default: the installed physics_sim/config/example_scene.yaml)
  * Path to the configuration file that will be used to spawn the different bodies.
    The separate spawner launch requires `config_file`; the node itself defaults to the installed example.
  * Scene files may compose other YAML files with a top-level `include` path or list
    of paths. Include paths are relative to the including file; included `bodies`
    are appended before local bodies, while other local values override included
    values. For example:
    ```yaml
    include:
      - panda_umi_robot_scene.yaml
      - panda_umi_pole_cameras_scene.yaml
    bodies:
      - name: red_cube
        # ...
    ```

* ~service_name (str, default: /physics_sim_ros/add_body)
  * Service that will be used to run the add body requests. The launch file overrides it from `sim_prefix`.

* ~cam_service_name (str, default: /physics_sim_ros/set_camera)
  * Service that used to run the set camera requests for physics engines that support debug visualization or for
    visualization nodes that support the set_camera service interface.

* ~joints_service_name (str, default: /physics_sim_ros/set_body_joints)
  * Service used to set the initial joint values of bodies that declare them in the scene.

* ~build_service_name (str, default: /physics_sim_ros/build)
  * Service used to build the simulation after the last body is added.

* ~use_sim_time (bool, default: true)
  * True: the node will use simulated time published in the /clock topic
  * False: the node will use system wall clock as the source of the get_clock().now() calls

##### 3.2.2. Services
###### Used
* ~add_body [physics_sim/AddBody](srv/AddBody.srv): Service used to sequentially spawn the elements of the bodies 
  list provided in the .yaml config file.
* ~set_camera [physics_sim/SetCamera](srv/SetCamera.srv): Service used to set the debug visualization camera to the 
  desired configuration.
* ~set_body_joints [physics_sim/SetBodyJoints](srv/SetBodyJoints.srv): Service used to set the initial joint values
  declared for a body.
* ~build [std_srvs/Trigger](https://github.com/ros2/common_interfaces/blob/master/std_srvs/srv/Trigger.srv): Service
  called once all bodies are added.


### 4. Additional discussion
Gazebo is convenient but heavy weight, and the underlying physics simulator is not very flexible. We found it is much
easier to use pybullet directly for physics simulations. Using the abstraction provided in this package interfaces to
other physics engines can be implemented without having to change the other components that are already using the
proposed standard interfaces.

Physics engine abstraction comes at the cost of less flexibility and complicates the usage of physics engine specific 
capabilities, however we believe that for simple usages it provides a simple way of integrating physics simulation into
any ROS ecosystem with little dependencies.


### 5. Backend tests

PyBullet is the default backend and the only provider shipped here. Its universal backend suite
checks URDF loading, camera rendering, force/torque sensing and joint control. External providers
own their engine-specific tests; this repository no longer carries MuJoCo-only test scripts.


### 6. Gazebo Harmonic backend

> External provider: the Gazebo backend is in the `physics_sim_gazebo` and `physics_sim_gazebo_py` packages, which
> are not in this repository. `ros_physics_engine.launch.py` refuses `physics_engine:=gazebo` and points to the
> provider's own launch file. This section describes that provider for reference.

The `gazebo` backend targets ROS 2 Jazzy and Gazebo Harmonic. It keeps the existing
`PhysicsSimulation.py`, `BodySpawner`, AddBody services, topic-based ros2_control interface, and
SimulationState output. Gazebo is the authoritative world for rigid-body dynamics, articulated robots,
contacts, and native sensors.

#### 6.1. Dependencies

Install the Jazzy integration packages in addition to Gazebo Harmonic:

```shell
sudo apt install ros-jazzy-ros-gz ros-jazzy-simulation-interfaces
```

Missing Gazebo dependencies are fatal when `physics_engine:=gazebo`; the node does not silently select
another backend.

#### 6.2. Launch

The normal stack launch path is unchanged. Set the simulation engine in the robot configuration:

```yaml
SIMULATION:
  engine: "gazebo"
```

The generic simulation launch then starts one Gazebo server, the ROS physics wrapper, BodySpawner, the
Gazebo clock bridge, and native sensor bridges. The committed `gazebo_example_scene.yaml` provides an
articulated robot with RGB-D, LiDAR, and force-torque sensors.

Gazebo remains paused internally and advances through the bridged native `ControlWorld` service. The
standard Jazzy `StepSimulation` implementation waits for the next periodic scene-state update before each
request and measured approximately 33.7 ms even for an empty world, so it is retained for external
compatibility but not used by the high-rate backend loop. One outer physics step requests exactly
`n_substeps` Gazebo iterations. Gazebo owns simulation time and is the sole publisher of `/clock`.

Gazebo internal real-time pacing is disabled because the ROS wrapper paces the lockstep loop. On the
reference development container, the complete example scene with contacts, RGB-D, GPU LiDAR, and F/T
measured 1.34 ms mean, 1.72 ms p99 request-to-snapshot latency over 500 steps. NVIDIA EGL and Ogre2 were
active during this measurement.

#### 6.3. Physics and control

A world-level Gazebo System plugin provides:

- Ordered joint position, velocity, and effort commands.
- Per-joint motor gains and effort/velocity limits from the existing `motor_params` YAML block.
- Direct joint reset and saved-state restore.
- Link poses, velocities, body mass, and coherent iteration-tagged state snapshots.
- World-frame base wrenches for the existing holonomic base controller.
- Contact position, normal, force, torque, body, and link information.

Fixed articulated robots use a fixed world joint so their base remains stationary while their arm joints
remain dynamic. Fixed scene objects without actuated joints use native SDF static semantics. Runtime body
addition and removal are supported.

#### 6.4. Native sensor separation

Sensor simulation remains a separate adapter layer but uses the same Gazebo world. Scene sensors are
injected into the generated SDF and bridged from Gazebo Transport to standard ROS messages.

Supported sensor types:

| Scene type | Gazebo sensor | ROS output |
| ---------- | ------------- | ---------- |
| `camera` | RGB-D camera | `Image` and `CameraInfo` for color and depth |
| `lidar` | GPU LiDAR | `LaserScan` |
| `6d_force_torque` | Joint force-torque | `WrenchStamped` |

For Gazebo, the generic stack does not auto-start the pyrender/Warp render engine. Existing
physics_sim_view discovery and visualization consume the bridged ROS topics directly.

#### 6.5. Current limitations

- Only ROS 2 Jazzy and Gazebo Harmonic are supported.
- The public AddBody interface remains URDF-only; URDF is converted to SDF at spawn time.
- RGB-D, LaserScan, and six-axis force-torque are implemented. Segmentation, PointCloud2 LiDAR, IMU,
  GPS, radar, and audio are not yet included.
- Saved state restores model and joint pose/velocity, not solver warm-start or contact-manifold state.
- Legacy debug-camera placement and runtime body recoloring are not implemented.

### 7. Tests

The commands that run the tests for this package are in the [repository README](../README.md#test).
Use `PHYSICS_SIM_PROVIDER=pybullet` to exercise the shipped provider in the contract tests.

