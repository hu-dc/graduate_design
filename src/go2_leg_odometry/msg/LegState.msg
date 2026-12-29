# Sensor timestamp and coordinate frame of the base/foot vectors below.
std_msgs/Header header
# Per-leg arrays are encoded in FR, FL, RR, RL order.
geometry_msgs/Point[4] foot_position
geometry_msgs/Vector3[4] foot_relative_velocity
geometry_msgs/Vector3[4] leg_body_velocity
float64[4] vertical_force
bool[4] support
float64[4] contact_age
float64[4] contact_confidence
float64[4] robust_weight
# K0, K1, K2, K3 body velocity in that order. NaN when there is no valid observation.
geometry_msgs/Vector3[4] estimates
uint8 support_count
bool velocity_valid
float64 multi_leg_rms
# Source IMU age in seconds. NaN when unavailable.
float64 imu_age
# Zero when no integrated pose is available at this timestamp.
uint64 odometry_segment
