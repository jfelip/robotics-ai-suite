# Array of constraint influences currently affecting the robot's motion.
# Published by the differential IK node for visualization purposes.

# Standard header with timestamp and frame_id (typically the world/base frame)
std_msgs/Header header

# Array of all active constraint influences
# Includes collision constraints, self-collision, and other constraints within their influence zone
policy_execution_guardrails_msgs/ConstraintInfluence[] influences
