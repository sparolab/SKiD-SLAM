# Actuator command in header.frame_id (robot body axes), never world/spawn axes.
# The simulator may use its own state for actuator stabilization only.
std_msgs/Header header
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
float64 yaw_rate
float64 yaw_acceleration
