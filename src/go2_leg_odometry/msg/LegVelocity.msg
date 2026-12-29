# One leg velocity observation in the main IMU frame, with its covariance and
# the K4 validity decision. This is the only message the shadow mode consumes.
std_msgs/Header header
# 0 = K3, 1 = K3-Bias, 2 = K4, 3 = K4-Bias
uint8 method
bool valid
# RejectReason of the K4 gate (0 = accepted).
uint8 reject_reason
int32 support_count
float64 effective_support
float64 confidence
geometry_msgs/Vector3 velocity
# Row major 3x3 covariance of the velocity.
float64[9] covariance
# Horizontal error the node itself expects, for diagnostics only.
float64 sigma
