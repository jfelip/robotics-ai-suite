# Robotics Performance Primitives

Canonical domain vocabulary shared across the RPP perception, geometry, and manipulation
components.

## TSDF and ESDF perception

### Capture and input

**Capture Cohort**:
A time-matched set of depth frames and camera calibrations from the active camera rig whose source
timestamps fall within the configured skew bound.
_Avoid_: Batch, frame bundle, snapshot (for raw inputs), **Surflet Cohort**

**Snapshot Manifest**:
The immutable record published for one **Capture Cohort**, pairing each camera observation with its
capture-time transform and provenance metadata.
_Avoid_: Input snapshot, frame manifest

### Field products and identity

**Field Bundle**:
An in-core grouping of a TSDF volume, its derived ESDF volume, and an optional surface mesh
produced from one **Snapshot Manifest**.
_Avoid_: Field snapshot (conflicts with **Snapshot Manifest**)

**Field Product**:
An immutable published TSDF, ESDF, or mesh message carrying grid metadata and a monotonic sequence
number derived from its source **Snapshot Manifest**.
_Avoid_: Output snapshot, volume message

**Field Generation**:
An immutable in-memory ESDF grid pinned by a read-only consumer for the duration of a single query
cycle so concurrent reads never mix two **Field Products**.
_Avoid_: Snapshot, cache generation

**Projection Cache Generation**:
A monotonic counter that invalidates precomputed voxel-to-pixel camera projection tables whenever
the grid geometry or camera calibration changes.
_Avoid_: Field generation, cache version

**Field Label**:
The human-readable startup name configured for a field-stream producer.
_Avoid_: Wire ID, instance ID

**Field Instance ID**:
The per-process wire identity generated once at field-stream startup so consumers immediately
distinguish a restarted producer from a prior incarnation.
_Avoid_: Field label, node name

### Fusion and geometry

**Confirmed Multiview**:
The fusion policy requiring a voxel to be observed consistently by at least two cameras before it
contributes to the output TSDF and ESDF.
_Avoid_: Multi-camera mode, strict fusion

**Robot Geometry Mask**:
A grid-aligned occupancy mask representing the robot's own collision geometry and any **Static
Exclusion Geometry** so known bodies are excluded from obstacle surface seeds.
_Avoid_: Self-filter, robot mask message

**Static Exclusion Geometry**:
The set of fixed **Cell** collision shapes (primitives and meshes, such as tables and camera poles)
expressed in a static reference frame and excluded from TSDF/ESDF surface generation via the
**Robot Geometry Mask**.
_Avoid_: Static obstacles, background mask

**Truncation Distance**:
The symmetric signed-distance band around an observed depth surface within which TSDF values are
integrated and clamped.
_Avoid_: Truncation band, max distance

## Semantic vision perception

**Vision Instance**:
A single-camera 2D semantic segmentation prediction consisting of a class label, confidence score,
bounding box, and pixel mask.
_Avoid_: Detection, 2D track

**Semantic Surflet**:
A single-camera 3D surface observation in camera optical coordinates built by lifting a **Vision
Instance** mask through aligned depth.
_Avoid_: Surfel, surface patch

**Support State**:
The per-pixel depth classification inside a **Semantic Surflet** region of interest distinguishing
measured surface pixels from missing or rejected depth.
_Avoid_: Depth mask, validity bitmask

**Surflet Cohort**:
A time-bounded cross-camera set of **Semantic Surflets** assembled for one multiview fusion cycle.
_Avoid_: Cohort, **Capture Cohort**

**Object Hypothesis**:
A single-cycle 3D object estimate formed by associating mutually consistent **Semantic Surflets**
from a **Surflet Cohort**.
_Avoid_: Fused object, cluster, clique

**Object Track**:
A temporally persistent 3D object identity (`TENTATIVE`, `CONFIRMED`, or `COASTING`) maintained
across cycles from incoming **Object Hypotheses**.
_Avoid_: Tracked object, world object

## Simulation and environments

**Cell**:
The fixed physical workspace, including tables or enclosures, exterior cameras, calibration tags,
and static fixtures.
_Avoid_: Workcell, stage, world

**Robot Configuration**:
A named assembly of a robot arm or mobile base, an end-effector, and on-robot sensors ready to be
spawned into a **Cell**.
_Avoid_: Robot profile, rig, embodiment

**Task Props**:
A reusable set of interactable objects, fixtures, or boards placed in a **Cell** that affords one
or more **Tasks**.
_Avoid_: Task objects, workbench setup, props

**Task**:
A specific objective over a **Cell** and **Task Props**, defining initial state, randomization
bounds, and success or scoring criteria.
_Avoid_: Scenario, benchmark, trial

**Environment**:
A runnable composition of a **Cell**, one or more **Robot Configurations**, **Task Props**, and an
optional **Task**.
_Avoid_: Simulation, world, setup

**Scene**:
The low-level body, sensor, and camera layout consumed directly by the physics simulator and
renderer.
_Avoid_: Environment, world file

## Motion, guardrails, and manipulation

**Policy Execution Guardrails (PEG)**:
The 1 kHz real-time differential inverse-kinematics and velocity-shaping layer that enforces
joint limits, self-collision avoidance, **Static Exclusion Geometry**, and live ESDF obstacle
clearance before commands reach the robot controller.
_Avoid_: Safety filter, IK node, constraint layer

**Control Mode**:
A named, mutually exclusive operating configuration managed by the mode orchestrator that pairs
an active arm controller with its required perception and guardrail states.
_Avoid_: Robot mode, state machine mode

**Action Chunk**:
A short time-indexed sequence of joint or end-effector targets emitted by a scripted planner or
vision-language-action policy and streamed to the robot by the action-chunk executor.
_Avoid_: Trajectory packet, policy batch

**Manipulation Coordinator**:
The high-level pick-and-place state machine (`IDLE`, `PICKING`, `HELD`, `PLACING`, `HOMING`)
that consumes fused **Object Tracks** and dispatches grasps and placements through **Action
Chunks**.
_Avoid_: Task planner, orchestrator

**End-Effector Profile**:
A declarative configuration specifying an end effector's geometry, grasp frames, and
visualization meshes so manipulation components stay independent of a specific robot package.
_Avoid_: Gripper config, tool URDF

## Deployment and runtime

**Site**:
One concrete RPP installation (simulated, development, or physical robot) combining a **Site
File** with its host-specific **Site Bundle** so the same release images run across machines.
_Avoid_: Deployment instance, host config, setup

**Site File**:
The single YAML manifest (`site.yaml`) declaring a **Site**'s hardware mode, ROS settings,
accelerator devices, image tags, CPU affinity masks, and per-service launch arguments.
_Avoid_: Config file, compose template

**Site Bundle**:
The host-local directory of rendered configs, camera registry, DDS profile, model weights, and
display credentials referenced by a **Site File**.
_Avoid_: Config folder, secrets folder

**Image Family**:
One purpose-built container image (`capture`, `control`, `calibration`, `perception`,
`orchestration`, `ui`, `simulation`, or `dev`) compiled from pinned sources in the release
manifest.
_Avoid_: Container image, service image

**Deployment Profile**:
A named subset of services rendered from a **Site File** (such as `full` for real hardware or
`sim-manipulation` for simulation) that determines which containers start together.
_Avoid_: Compose profile, stack preset

**Staged Bring-up**:
The ordered startup sequence that launches services in dependency order, verifies readiness gates
at each stage, configures controllers inactive, and enforces single-project ownership.
_Avoid_: Startup script, compose up

**Disarmed Start**:
The mandatory initial state of a real-hardware **Staged Bring-up** in which sensors publish
fresh feedback, arm controllers remain inactive, the gripper is not homed, and no motion runs
until an operator explicitly authorizes a **Control Mode**.
_Avoid_: Safe mode, idle boot

**Release Bundle**:
A frozen, SHA-256-verified archive of **Image Families**, acceptance evidence, and provenance
metadata used to transfer, qualify, or roll back a candidate release.
_Avoid_: Artifact tarball, image export

**Cutover**:
The supervised transition on a physical robot cell from an existing baseline stack to a verified
**Release Bundle**, gated by **Disarmed Start** and explicit rollback criteria.
_Avoid_: Hardware deploy, robot launch
