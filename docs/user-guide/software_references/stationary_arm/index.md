# Stationary Arm Reference Software

The Stationary Arm reference software series provide reference workflows for fixed robotic arms operating in structured environments. Built on ROS 2, these demos cover vision-guided pick-and-place and policy-guarded manipulation in both simulation and physical hardware deployment.

<Grid columns="2">

<GridCard title="Robotics Performance Primitives (RPP)" to="/development-stack/software_references/stationary_arm/rpp/">

ROS 2 Jazzy tabletop manipulation with MuJoCo 4 + SAPIEN 3 simulation, OpenVINO™ semantic and TSDF/ESDF perception, 1 kHz Policy Execution Guardrails, optional Pi0.5 VLA, and Franka FR3 deployment.

</GridCard>

<GridCard title="Vision and Controls Simulation Demo" to="/development-stack/software_references/stationary_arm/simulation/rvc_sim/">

Validate the vision-guided pick-and-place workflow in simulation before physical deployment.

</GridCard>

<GridCard title="Vision and Controls Deployment Demo" to="/development-stack/software_references/stationary_arm/deployment/rvc_deploy/">

Deploy object detection, pose and grasp selection, ROS 2 task orchestration, and arm control on a physical UR5e arm.

</GridCard>

</Grid>
