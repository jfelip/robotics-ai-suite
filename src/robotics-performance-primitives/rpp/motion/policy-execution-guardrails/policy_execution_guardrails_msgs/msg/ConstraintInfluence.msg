# Message representing the influence of a constraint on the robot's motion.
# This is used for visualization of collision avoidance and other constraint effects.

# Unique identifier/name for this constraint
string name

# Type of constraint: "collision", "self_collision", "joint_limit", "workspace", etc.
string constraint_type

# Current distance from the constraint surface (positive = safe, negative = violated)
# For collision constraints, this is the signed distance to the obstacle surface.
# Units: meters
float64 distance

# Norm of the constraint gradient in joint space.
float64 gradient_norm

# Euclidean distance between robot_point and obstacle_point as rendered.
float64 witness_segment_length

# Age of the cached collision row in control ticks.
int32 row_age

# Source ESDF product generation/sequence, or zero for non-ESDF rows.
uint64 source_generation

# Sampled ESDF vertex key, or -1 for non-ESDF rows.
int64 esdf_vertex_key

# Influence magnitude [0.0-1.0]
# 1.0 = constraint is at minimum distance (fully active)
# 0.0 = constraint is at/beyond influence distance (not affecting motion)
float64 influence

# Closest point on the robot surface in world frame (witness point)
# For collision constraints, this is the closest point on the robot link to the obstacle.
geometry_msgs/Point robot_point

# Closest point on the constraint surface in world frame (witness point)
# For collision constraints, this is the closest point on the obstacle to the robot.
geometry_msgs/Point obstacle_point

# Name of the robot link/body involved in this constraint
string robot_link

# Name of the obstacle or constraint object
string obstacle_name

# Whether this constraint is currently actively limiting motion
# True if the constraint is affecting the computed velocity
bool is_active
