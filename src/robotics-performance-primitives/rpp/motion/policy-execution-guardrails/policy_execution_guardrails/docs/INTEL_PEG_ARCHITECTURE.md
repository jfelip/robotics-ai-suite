# Intel PEG architecture

This document describes the `intel_peg_node` IK node and the `intel_peg` solver. The node
is the ROS layer: parameters, inputs, outputs, services, diagnostics and the control
thread. The solver libraries own the kinematics, the collision and ESDF rows, the row
caches and the QP and CBF solves.

| Code | Role |
|---|---|
| `src/intel_peg_node.cpp` | Node construction: robot model, collision geometry, controller, ROS interfaces, `main()`. |
| `src/intel_peg_node/node_parameters.cpp` | Declaration, validation and printout of the parameters, and the `method` presets. |
| `src/intel_peg_node/input_handlers.cpp` | Joint state, twist, joint velocity and ESDF callbacks, and the enable services. |
| `src/intel_peg_node/control_loop.cpp` | The control thread and the per-tick `Update()` phases. |
| `src/intel_peg_node/collision_services.cpp` | The obstacle services. |
| `src/intel_peg_node/diagnostics.cpp`, `trace.cpp` | Diagnostics, influences, markers and the command trace. |
| `src/intel_peg/peg_controller.cpp` | `PegController`: row scheduling and caches, primary solve, safety filter. |
| `src/intel_peg/fcl_collision_rows.cpp` | `PrimitiveFclCollisionChecker`: robot geometry, obstacles, self and obstacle rows. |
| `src/intel_peg/esdf_collision_rows.cpp`, `include/.../double_buffered_esdf.hpp` | ESDF rows and the lock-free ESDF generation buffer. |
| `src/intel_peg/kinematic_chain.cpp` | Forward kinematics and Jacobians. |
| `src/intel_peg/dense_qp.cpp`, `cbf_safety_filter.cpp` | The dense ADMM QP and the CBF filter QP. |
| `src/intel_peg/urdf_collision_model.cpp`, `collision_source_model.cpp`, `attachment_state.cpp` | URDF chain and collision geometry, collision source links, attached bodies. |

## Runtime structure

```mermaid
flowchart LR
  subgraph INPUTS[Inputs]
    PARAMS[Parameters\nstartup / static]
    JS[JointState\njoint_state_topic\nproducer rate]
    TW[TwistStamped or Float64MultiArray\ntwist / joint velocity input\nlatest value + timeout]
    ESDF[EsdfProduct\nesdf_volume_topic\nproducer rate]
    ENABLE[SetBool\n~/enable\nevent-driven]
    OBST[Obstacle services\n~/add_collision ...\nevent-driven]
  end

  subgraph NODE[C++ intel_peg_node node\nMultiThreadedExecutor: 4 threads]
    JSCB[Joint-state callback\nlatest snapshot]
    TWCB[Twist callback\nlatest snapshot]
    ESCB[ESDF callback + TF2\nlatest generation]
    SRV[Activation callback]
    OSRV[Obstacle callbacks\ncollision_mutex_]
    TIMER[Dedicated control thread\nsteady-clock\nconfigured: rate\ndefault: 1000 Hz]
    DTIMER[Diagnostics timer\nconfigured: diagnostics_rate\ndefault: 1 Hz]
    ITIMER[Influence timer\nconfigured: diagnostics_rate\ndefault: 1 Hz]
    MTIMER[Marker timer\nconfigured: debug_marker_rate\ndefault: 10 Hz]
    STATE[(Latest q, qdot, twist\nstate_mutex_)]
    SNAP[(Last solve/result/rows\nstate_mutex_)]
  end

  subgraph NATIVE[Native Intel PEG]
    BUF[DoubleBufferedEsdf\natomic active generation]
    CHAIN[KinematicChain\nFK + task Jacobian]
    FCL[FCL obstacle constraints\nmesh / primitives]
    SELF[Self-collision constraints\nmesh pairs]
    CACHE[FCL row cache\nperiodic / round-robin]
    ESDFROWS[ESDF mesh-vertex constraints\npriority + round-robin budget]
    ESDFCACHE[ESDF row cache\nmax age + nearest rows]
    MERGE[Merge constraint rows\nFCL + self + ESDF]
    QP[CbfSafetyFilter\nDenseQpSolver]
    RESULT[PegSolveResult]
  end

  PARAMS -.-> NODE
  JS -->|stream| JSCB --> STATE
  TW -->|stream| TWCB --> STATE
  ESDF -->|stream| ESCB --> BUF
  ENABLE -->|event| SRV --> STATE
  OBST -->|event| OSRV --> FCL

  STATE -->|latest valid snapshot| TIMER
  TIMER --> CHAIN
  TIMER --> FCL --> CACHE
  TIMER --> SELF --> CACHE
  TIMER --> BUF --> ESDFROWS --> ESDFCACHE
  CHAIN --> FCL
  CHAIN --> SELF
  CHAIN --> ESDFROWS
  CACHE --> MERGE
  ESDFCACHE --> MERGE
  MERGE --> QP --> RESULT
  RESULT --> SNAP
  TIMER -->|configured: output_rate\ndefault: control rate| OUT[Float64MultiArray\nvelocity command]

  SNAP --> DTIMER -->|configured: diagnostics_rate\ndefault: 1 Hz| DIAG[DiagnosticArray\n/runtime_diagnostics]
  SNAP --> ITIMER -->|configured: diagnostics_rate\ndefault: 1 Hz| INF[ConstraintInfluenceArray\n/constraint_influences]
  SNAP --> MTIMER -->|configured: debug_marker_rate\ndefault: 10 Hz| MARK[MarkerArray\n/debug/marker_array]
  OUT --> HW[Velocity controller]
  MARK --> RVIZ[RViz]
```

The PEG nodes of the RPP robot stacks run with the panda UMI arm at 1000 Hz, with joint
states at about 2 kHz and ESDF products at about 8 to 12 Hz.

## Collision row flavors

`PegController::RowsForStep` refreshes the FCL rows on the schedule that `method` selects,
and serves cached rows in between:

| `method` | Schedule |
|---|---|
| `intel_peg`, `intel_peg_dense_cached_rr` | Round robin: every tick refreshes a window of the obstacle pairs and of the self-collision pairs, sized so that each pair is refreshed once per `peg_collision_update_period` ticks. The pair budgets cap the window, and `peg_collision_max_row_age` forces a refresh of rows that got too old. |
| `intel_peg_dense_cached` | All pairs every `peg_collision_update_period` ticks, cached rows in between. |
| `intel_peg_dense` | All pairs on every tick. |

Adding, moving or removing an obstacle resets the row cache, so the next tick refreshes
every pair.

## Obstacle services

`~/add_collision` parses the JSON obstacle (sphere, box, cylinder or capsule) and adds it
to the FCL checker; an obstacle with the same name is replaced. `~/update_collision_pose`
moves an obstacle by name (an all-zero orientation keeps the current one), and
`~/remove_collision` removes it. The services hold `collision_mutex_`, which the control
thread holds during each solve, so an obstacle change waits for the current tick.

## ESDF filtering and recovery

ESDF products are accepted only when they carry an applied robot geometry mask
(`mask_applied` and provenance confirmation) and their product timestamp is
within `esdf_stale_timeout_sec`. The upstream field-stream node applies the
mask before ESDF propagation; the controller does not duplicate voxel
rasterization. Native mesh witnesses are then admitted to the ESDF row cache
only after they have appeared in `esdf_min_persistence_generations` distinct
product generations. A new generation resets the persistence streak for
witnesses that are absent from it, so a one-frame collider cannot reach the
CBF. Already admitted rows retain the existing cache age policy.

When a primary or CBF solve does not converge, the node enters a bounded
recovery state instead of immediately deactivating. It retries at the normal
control cadence and linearly ramps the finite projected escape command toward
zero over `deactivation_zero_duration_sec`. Explicit deactivation now ramps the
last published joint velocity to zero over `deactivation_ramp_duration_sec`
(default 60 ms), publishing on every control tick before marking the IK
inactive. A converged retry restores full
output and clears the failure state. A finite, velocity-bounded escape command
keeps recovery active beyond the timeout so the arm can continue moving toward
clearance; deactivation is reserved for invalid escape output or
non-retryable failures. Diagnostics expose recovery state, escape validity,
remaining time, filtered rows, and rejected ESDF product counts.

### Rate summary

| Path | Interface | Rate or trigger | Current role |
|---|---|---|---|
| Joint state input | `joint_state_topic` | Producer-defined stream | Latest valid joint positions and velocities |
| Twist input | `twist_input_topic` | Producer-defined stream; latest value is used | Desired Cartesian velocity, rejected after `cmd_timeout` |
| Joint velocity input | `joint_velocity_input_topic` | Producer-defined stream; latest value is used | Desired joint velocity, rejected after `cmd_timeout` |
| ESDF input | `esdf_volume_topic` | Producer-defined stream | Latest immutable typed ESDF generation |
| Activation input | `~/enable` | Event-driven | Enable or disable command generation |
| Obstacle input | `~/add_collision`, `~/update_collision_pose`, `~/remove_collision` | Event-driven | FCL obstacles |
| Control processing | Dedicated steady-clock thread | `rate`, default 1000 Hz | One snapshot, cache refresh, constraint merge, and native solve |
| Velocity output | `joint_vel_output_topic` | `output_rate`, defaults to `rate` | Joint velocity command of the chain joints |
| Diagnostics output | `/runtime_diagnostics` | `diagnostics_rate`, default 1 Hz | Timing, readiness, convergence, and cache state; the rates and solve time of the last second as `<metric>_mean`, `_std` and `_p99` (for example `solve_ms_p99`, `output_freq_hz_mean`) |
| Influence output | `/constraint_influences` | `diagnostics_rate`, default 1 Hz | Current FCL, self-collision, and ESDF row influences |
| Marker output | `debug_marker_topic` | `debug_marker_rate`, default 10 Hz | Collision witness line markers for RViz |

## Callback ownership

| Callback | Group | Reads | Writes | Controller mutation |
|---|---|---|---|---|
| Joint state | `state_callback_group` | JointState message | Latest joint snapshot | No |
| Twist | `twist_callback_group` | TwistStamped message | Latest twist snapshot | No |
| Joint velocity | `joint_velocity_callback_group` | Float64MultiArray message | Latest joint velocity snapshot | No |
| ESDF | `esdf_callback_group` | `EsdfProduct`, TF2 | `DoubleBufferedEsdf` generation | ESDF buffer only |
| Activation service | Node service callback group | SetBool request | `active_`, error streak | No |
| Obstacle services | Node service callback group | Obstacle requests | FCL obstacles under `collision_mutex_` | Row cache reset |
| Control thread | Dedicated `std::thread` | Latest snapshots, ESDF generation | Controller cache, acceleration state, result snapshot | **Yes, sole owner** |
| Diagnostics | `diagnostics_callback_group` | Last result snapshot | DiagnosticArray | No |
| Influences | `diagnostics_callback_group` | Last row snapshot | ConstraintInfluenceArray | No |
| Markers | `diagnostics_callback_group` | Last row snapshot | MarkerArray | No |

The callback groups are mutually exclusive. Different groups may execute concurrently on different executor threads. The `state_mutex_` protects the latest input and output snapshots. The control callback copies inputs before solving and should not hold the mutex during native computation or ROS publication.

## Control-cycle data flow

```mermaid
sequenceDiagram
  participant JS as JointState callback
  participant TW as Twist callback
  participant ES as ESDF callback
  participant C as Control callback
  participant B as DoubleBufferedEsdf
  participant F as FCL/cache
  participant E as ESDF rows/cache
  participant Q as CBF/QP
  participant O as Velocity publisher

  JS->>JS: Validate names and positions
  JS->>C: Replace latest q/qdot snapshot
  TW->>TW: Replace latest twist and timestamp
  ES->>ES: Validate product and resolve TF
  ES->>B: Atomically replace active generation
  C->>C: Copy latest inputs under state_mutex_
  C->>C: Reject stale, inactive, or missing input
  C->>F: Refresh configured collision window
  F->>F: Store rows in FCL cache
  C->>B: Acquire one immutable ESDF generation
  B->>E: Query selected mesh vertices
  E->>E: Refresh ESDF row cache
  F->>Q: Provide cached FCL rows
  E->>Q: Provide cached ESDF rows
  Q->>Q: Solve native safety-filtered velocity
  Q-->>C: PegSolveResult
  C->>C: Update result/row snapshot
  C->>O: Publish when output phase reaches output rate
```

## Where blocking can occur

The native solve is only one part of the control callback. The complete callback also includes:

- Copying Eigen input vectors under `state_mutex_`.
- FCL transform updates and collision-cache refreshes.
- Mesh vertex transformation and ESDF queries.
- ESDF row-cache packing and sorting.
- Eigen allocations caused by copied vectors and row snapshots.
- ROS publisher calls from the control callback.
- Executor scheduling and callback-group contention.

The control loop now runs on a dedicated steady-clock thread. Its cadence is independent of executor worker availability. ROS subscriptions, services, and observability timers remain on the multithreaded executor.

The diagnostics, influence, and marker timers share `diagnostics_callback_group`, so they cannot run simultaneously with one another, but they can run concurrently with the control callback. Their publication work can still consume executor worker time and DDS resources.

## Measurement guidance

Use a unique node name and avoid duplicate publishers when measuring:

```bash
ros2 node list
ros2 node info /intel_peg
ros2 topic info /runtime_diagnostics -v
ros2 topic info /your_velocity_topic -v
```

The runtime diagnostics contain node-side counters:

- `control_ticks`: number of control timer callbacks entered.
- `output_publishes`: number of velocity messages published by the node.
- `solve_duration_ms`: duration measured inside `Update()`.

Compare counter deltas over a known interval with `ros2 topic hz`. If `control_ticks` is near the configured control rate but `output_publishes` is lower, inspect output-rate gating or publisher behavior. If both are low while `solve_duration_ms` is small, the loss is in timer scheduling or executor availability rather than the native solver.

## Dedicated control-thread architecture

Control execution is separated from the ROS executor:

```mermaid
flowchart LR
  EXEC[MultiThreadedExecutor\nROS callbacks and services] --> INPUTS[(Latest input snapshots)]
  INPUTS --> CTRL[Dedicated steady-clock\ncontrol thread]
  CTRL --> NATIVE[PegController::Solve]
  NATIVE --> CMD[(Latest velocity command)]
  CMD --> PUB[Output publisher path]
  CTRL --> RESULT[(Latest result snapshot)]
  RESULT --> OBS[Low-rate diagnostics\ninfluences and markers]
```

The control thread owns `PegController::Solve`, the controller cache, acceleration state, and the output-rate phase accumulator. It does not require changing the native solver API. The executor owns ROS callbacks and low-rate observability publication.
