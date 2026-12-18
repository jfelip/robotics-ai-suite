# Manipulation

The Robotics AI Suite integrates **MoveIt 2** and **MoveIt 2 Servo** on top of
ROS 2 for motion planning and real-time Cartesian control of multi-axis robotic
arms, alongside OpenVINO™-accelerated imitation learning and vision-language-action
(VLA) policies. These capabilities power vision-guided pick-and-place and bimanual
task execution on both simulated and physical hardware.

## Manipulation Reference Workflows

<Grid columns="2">

<GridCard title="Robotics Performance Primitives (RPP)" to="/development-stack/software_references/stationary_arm/rpp/">

ROS 2 Jazzy manipulation stack with MuJoCo 4 + SAPIEN simulation, OpenVINO™ semantic and TSDF/ESDF perception, 1 kHz Policy Execution Guardrails, and Franka FR3 deployment tooling.

</GridCard>

<GridCard title="Stationary Arm Reference Software" to="/development-stack/software_references/stationary_arm/">

Vision-guided pick-and-place workflows built on ROS 2 and MoveIt 2 Servo, in Gazebo simulation and UR5e physical deployment.

</GridCard>

<GridCard title="Gazebo Pick & Place Demo" to="/development-stack/software_references/stationary_arm/simulation/picknplace/">

Coordinate two UR5 arms and a mobile robot on a conveyor line using MoveIt 2 and Nav2.

</GridCard>

<GridCard title="Imitation Learning (ACT)" to="/development-stack/software_references/humanoid/sample_pipelines/imitation_learning_act/">

Fine bimanual manipulation using Action Chunking with Transformers optimized with OpenVINO™.

</GridCard>

<GridCard title="Diffusion Policy" to="/development-stack/software_references/humanoid/sample_pipelines/diffusion_policy/">

Visuomotor diffusion-policy pipeline for contact-rich manipulation tasks with OpenVINO™ acceleration.

</GridCard>

<GridCard title="Robotics Diffusion Transformer (RDT)" to="/development-stack/software_references/humanoid/sample_pipelines/robotics_diffusion_transformer/">

Bimanual manipulation foundation model running in MuJoCo simulation and on ALOHA robots.

</GridCard>

<GridCard title="Model Predictive Control (OCS2 + MuJoCo)" to="/development-stack/software_references/humanoid/sample_pipelines/mpc_demo/">

Combine ACT imitation learning with OCS2 model predictive control in MuJoCo simulation.

</GridCard>

</Grid>
