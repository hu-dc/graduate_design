#include "go2_leg_odometry/leg_measurement_model.hpp"

namespace go2_leg_odometry {

Eigen::Matrix3d skew_matrix(const Eigen::Vector3d &v) {
  Eigen::Matrix3d matrix;
  matrix << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return matrix;
}

LegMeasurementModel evaluate_leg_measurement(const Eigen::Matrix3d &rotation_wi,
                                             const Eigen::Vector3d &velocity_w,
                                             const Eigen::Vector3d &measurement_imu) {
  const Eigen::Matrix3d rotation_t = rotation_wi.transpose();
  LegMeasurementModel model;
  model.predicted = rotation_t * velocity_w;
  model.residual = measurement_imu - model.predicted;
  model.jacobian.block<3, 3>(0, 0) = -skew_matrix(model.predicted);
  model.jacobian.block<3, 3>(0, 3) = -rotation_t;
  return model;
}

}  // namespace go2_leg_odometry
