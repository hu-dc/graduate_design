#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace go2_leg_odometry {

/// Observation model of the leg velocity inside FAST-LIO2.
///
///   z = v_I^I (kinematic velocity in the IMU frame)
///   h(x) = R_WI^T v^W
///   r = z - h(x)
///
/// With the right perturbation R_true = R exp([dtheta]x) the first order
/// expansion is
///
///   h(x + dx) = R^T v + [R^T v]x dtheta + R^T dv
///
/// The filter consumes the Jacobian of the residual r = z - h, so the 3x6
/// block over (dtheta, dv) is
///
///   dr/dx = [ -[R^T v]x , -R^T ]
///
/// (the sign flip is easy to miss: the observation function Jacobian is the
/// negated block).
struct LegMeasurementModel {
  Eigen::Vector3d predicted;   ///< h(x)
  Eigen::Vector3d residual;    ///< z - h(x)
  Eigen::Matrix<double, 3, 6> jacobian;  ///< dr/dx over (dtheta, dv)
};

LegMeasurementModel evaluate_leg_measurement(const Eigen::Matrix3d &rotation_wi,
                                             const Eigen::Vector3d &velocity_w,
                                             const Eigen::Vector3d &measurement_imu);

/// Skew symmetric matrix, duplicated here to keep the model header standalone.
Eigen::Matrix3d skew_matrix(const Eigen::Vector3d &v);

}  // namespace go2_leg_odometry
