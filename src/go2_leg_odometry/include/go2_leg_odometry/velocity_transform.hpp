#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace go2_leg_odometry {

/// Result of moving a velocity observation from the body origin to the main IMU
/// origin and expressing it in the IMU frame.
struct ImuVelocityObservation {
  Eigen::Vector3d velocity_imu{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity()};
};

/// Covariance of the body-origin velocity observation that belongs to the
/// sensor propagation part and therefore must not be counted twice when the
/// lever-arm term is added.
struct CovarianceSplit {
  Eigen::Matrix3d propagated{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d contact{Eigen::Matrix3d::Zero()};
};

/// Splits an empirical covariance into the propagated (sensor noise) part and
/// the residual contact/model part. The propagated part is a scalar times the
/// identity, so the split is only meaningful for the scalar R3 model.
CovarianceSplit split_covariance(const Eigen::Matrix3d &covariance, double propagated_sigma);

/// Transforms a body-origin velocity observation into the IMU frame at the IMU
/// origin.
///
///   v_I^B = v_K^B + A omega^B ,   A = -[p_BI]_x
///   Sigma_vI^B = Sigma_vK^B + A Sigma_omega A^T + C A^T + A C^T
///   Sigma_vI^I = R_IB Sigma_vI^B R_IB^T
///
/// `cross` is Cov(delta v_K, omega). It is zero when the velocity error and the
/// gyro error are treated as independent; the caller decides whether the
/// empirical R3 already contains the gyro contribution.
ImuVelocityObservation transform_to_imu(const Eigen::Vector3d &velocity_base,
                                        const Eigen::Matrix3d &covariance_base,
                                        const Eigen::Vector3d &omega_base,
                                        const Eigen::Matrix3d &covariance_omega,
                                        const Eigen::Matrix3d &cross,
                                        const Eigen::Isometry3d &base_from_imu);

/// Skew symmetric helper, public for the tests.
Eigen::Matrix3d skew(const Eigen::Vector3d &v);

}  // namespace go2_leg_odometry
