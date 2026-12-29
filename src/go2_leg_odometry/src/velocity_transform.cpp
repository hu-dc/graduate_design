#include "go2_leg_odometry/velocity_transform.hpp"

namespace go2_leg_odometry {

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d matrix;
  matrix << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return matrix;
}

CovarianceSplit split_covariance(const Eigen::Matrix3d &covariance, double propagated_sigma) {
  CovarianceSplit split;
  const double propagated = propagated_sigma * propagated_sigma;
  const double empirical = covariance.trace() / 3.0;
  const double contact = empirical - propagated;
  const double safe_contact = contact > 0.0 ? contact : 0.0;
  split.propagated = propagated * Eigen::Matrix3d::Identity();
  split.contact = safe_contact * Eigen::Matrix3d::Identity();
  return split;
}

ImuVelocityObservation transform_to_imu(const Eigen::Vector3d &velocity_base,
                                        const Eigen::Matrix3d &covariance_base,
                                        const Eigen::Vector3d &omega_base,
                                        const Eigen::Matrix3d &covariance_omega,
                                        const Eigen::Matrix3d &cross,
                                        const Eigen::Isometry3d &base_from_imu) {
  const Eigen::Matrix3d rotation = base_from_imu.linear();
  const Eigen::Matrix3d lever = -skew(base_from_imu.translation());
  const Eigen::Matrix3d rotation_t = rotation.transpose();

  const Eigen::Vector3d velocity_body = velocity_base + lever * omega_base;

  Eigen::Matrix3d covariance_body = covariance_base + lever * covariance_omega * lever.transpose() +
                                    cross * lever.transpose() + lever * cross.transpose();
  // Guard against round off: the expression is symmetric by construction.
  covariance_body = 0.5 * (covariance_body + covariance_body.transpose());

  ImuVelocityObservation result;
  result.velocity_imu = rotation_t * velocity_body;
  result.covariance = rotation_t * covariance_body * rotation;
  result.covariance = 0.5 * (result.covariance + result.covariance.transpose());
  return result;
}

}  // namespace go2_leg_odometry
