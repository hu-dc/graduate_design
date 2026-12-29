#pragma once

// Week 9: tight coupling of the reliable leg velocity into the FAST-LIO2
// error-state filter.  The code in this header is deliberately independent of
// the ROS node so that the numerical core can be tested on synthetic states.
//
// State order of the unchanged FAST-LIO2 23-dof error state (IKFoM):
//   0..2   pos             3..5   rot (SO3)
//   6..8   offset_R_L_I    9..11  offset_T_L_I
//   12..14 vel             15..17 bg
//   18..20 ba              21..22 grav (S2)
//
// Observation (measurement at the main IMU origin, expressed in the main IMU
// frame):
//   h(x) = R_WI^T v_W
//   r    = z - h(x)
//   H_h  = [ 0_3x3  [R^T v]_x  0_3x6  R^T  0_3x8 ]
// The residual Jacobian used by the week-8 shadow code is H_r = -H_h; only the
// observation Jacobian H_h may be used with the Kalman gain below.

#include <cmath>
#include <algorithm>
#include <limits>
#include <optional>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>

namespace research {

using Matrix23d = Eigen::Matrix<double, 23, 23>;
using Vector23d = Eigen::Matrix<double, 23, 1>;
using Matrix3x23d = Eigen::Matrix<double, 3, 23>;
using Matrix23x3d = Eigen::Matrix<double, 23, 3>;

enum class LegUpdateReject : int {
  kNone = 0,
  kInvalidInput = 1,
  kObservationCovariance = 2,
  kInnovationCovariance = 3,
  kCorrectionBound = 4,
  kPosterior = 5,
};

struct LegUpdateOptions {
  // Reject an update whose velocity/attitude correction is implausibly large.
  double max_velocity_correction{2.0};   // m/s
  double max_rotation_correction{0.35};  // rad
  // Optional NIS gate, disabled by default (week 9 requirement).
  double nis_gate{0.0};
  double huber_threshold{0.0};
};

struct LegUpdateResult {
  bool ok{false};
  LegUpdateReject reject{LegUpdateReject::kInvalidInput};
  double nis{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector3d residual{Eigen::Vector3d::Zero()};
  Vector23d dx{Vector23d::Zero()};
  Matrix23d covariance{Matrix23d::Identity()};
  Matrix23x3d gain{Matrix23x3d::Zero()};
  double weight{1.0};
  double trace_before{0.0};
  double trace_after{0.0};
  double min_eigenvalue_after{0.0};
};

inline Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

/// Observation Jacobian of h(x) = R^T v at the current linearisation point.
inline Matrix3x23d legObservationJacobian(const Eigen::Matrix3d &rotation_wi,
                                          const Eigen::Vector3d &h_body) {
  Matrix3x23d H = Matrix3x23d::Zero();
  H.block<3, 3>(0, 3) = skew(h_body);
  H.block<3, 3>(0, 12) = rotation_wi.transpose();
  return H;
}

inline std::optional<Eigen::Matrix3d> boundedObservationCovariance(
    const Eigen::Matrix3d &physical, double scale, double sigma_min, double sigma_max) {
  if (!physical.allFinite() || !physical.isApprox(physical.transpose(), 1e-10) ||
      !std::isfinite(scale) || scale <= 0. || !std::isfinite(sigma_min) ||
      !std::isfinite(sigma_max) || sigma_min <= 0. || sigma_max < sigma_min)
    return std::nullopt;
  const Eigen::Matrix3d symmetric = physical*.5 + physical.transpose()*.5;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(symmetric);
  if (eigen.info()!=Eigen::Success || eigen.eigenvalues().minCoeff()<=0.)
    return std::nullopt;
  const double low=sigma_min*sigma_min, high=sigma_max*sigma_max;
  const Eigen::Vector3d values = scale*eigen.eigenvalues();
  if (values.minCoeff()>=low && values.maxCoeff()<=high) return scale*symmetric;
  const auto capped=values.cwiseMax(low).cwiseMin(high);
  const Eigen::Matrix3d result=eigen.eigenvectors()*capped.asDiagonal()*eigen.eigenvectors().transpose();
  return .5*(result+result.transpose());
}

/// One scan-end leg velocity update.  `h_body` is the predicted velocity
/// R_WI^T v_W, `z_body` the measured velocity in the same frame and origin.
inline LegUpdateResult computeLegUpdate(const Matrix23d &P, const Eigen::Matrix3d &rotation_wi,
                                        const Eigen::Vector3d &h_body,
                                        const Eigen::Vector3d &z_body,
                                        const Eigen::Matrix3d &observation_covariance,
                                        const LegUpdateOptions &options = {},
                                        const Eigen::Matrix3d *observation_projector = nullptr) {
  LegUpdateResult result;
  result.covariance = P;
  if (!P.allFinite() || !rotation_wi.allFinite() || !h_body.allFinite() ||
      !z_body.allFinite() || !observation_covariance.allFinite()) {
    result.reject = LegUpdateReject::kInvalidInput;
    return result;
  }

  if (!observation_covariance.isApprox(observation_covariance.transpose(), 1e-10)) {
    result.reject = LegUpdateReject::kObservationCovariance;
    return result;
  }
  Eigen::LLT<Eigen::Matrix3d> observation_check(observation_covariance);
  if (observation_check.info() != Eigen::Success) {
    result.reject = LegUpdateReject::kObservationCovariance;
    return result;
  }

  Matrix3x23d H = legObservationJacobian(rotation_wi, h_body);
  Eigen::Vector3d residual = z_body - h_body;
  Eigen::Matrix3d noise = observation_covariance;
  if (observation_projector) {
    // Complete the selected subspace with independent, zero-Jacobian dummy
    // measurements. This is algebraically the reduced-dimensional update.
    const Eigen::Matrix3d &p = *observation_projector;
    H = (p * H).eval();
    residual = (p * residual).eval();
    noise = p * observation_covariance * p.transpose() + Eigen::Matrix3d::Identity() - p;
  }
  if (!residual.allFinite()) {
    result.reject = LegUpdateReject::kInvalidInput;
    return result;
  }

  const Eigen::Matrix3d S = H * P * H.transpose() + noise;
  const Eigen::Matrix3d S_sym = 0.5 * (S + S.transpose());
  Eigen::LLT<Eigen::Matrix3d> solver(S_sym);
  if (solver.info() != Eigen::Success) {
    result.reject = LegUpdateReject::kInnovationCovariance;
    return result;
  }

  const double nis = residual.dot(solver.solve(residual));
  if (!std::isfinite(nis)) {
    result.reject = LegUpdateReject::kInnovationCovariance;
    return result;
  }
  if (options.nis_gate > 0.0 && nis > options.nis_gate) {
    result.reject = LegUpdateReject::kInnovationCovariance;
    result.nis = nis;
    return result;
  }

  // Use the nominal innovation to choose a candidate soft weight. Recompute the
  // gain and the Joseph update using the same effective covariance.
  const double distance = std::sqrt(std::max(0.0, nis));
  if (options.huber_threshold > 0.0 && distance > options.huber_threshold) {
    result.weight = options.huber_threshold / distance;
    solver.compute(S_sym + (1.0 / result.weight - 1.0) * noise);
    if (solver.info() != Eigen::Success) {
      result.reject = LegUpdateReject::kInnovationCovariance;
      return result;
    }
  }
  // K = P H^T S^-1, computed as solve(S, (H P)^T)^T.
  const Matrix23x3d K = solver.solve(H * P).transpose();

  Vector23d dx = K * residual;
  if (!dx.allFinite()) {
    result.reject = LegUpdateReject::kInvalidInput;
    return result;
  }
  if (dx.segment<3>(3).norm() > options.max_rotation_correction ||
      dx.segment<3>(12).norm() > options.max_velocity_correction) {
    result.reject = LegUpdateReject::kCorrectionBound;
    result.nis = nis;
    return result;
  }

  // Joseph form keeps the posterior symmetric and positive semi-definite even
  // when K is computed with a slightly ill-conditioned S.
  const Matrix23d A = Matrix23d::Identity() - K * H;
  Matrix23d posterior = A * P * A.transpose() + (K * noise * K.transpose()) / result.weight;
  posterior = 0.5 * (posterior + posterior.transpose()).eval();
  if (!posterior.allFinite()) {
    result.reject = LegUpdateReject::kPosterior;
    return result;
  }

  Eigen::SelfAdjointEigenSolver<Matrix23d> eigen(posterior, Eigen::EigenvaluesOnly);
  const double min_eigen = eigen.info() == Eigen::Success ? eigen.eigenvalues().minCoeff()
                                                          : -1.0;
  if (!(min_eigen > -1e-9)) {
    result.reject = LegUpdateReject::kPosterior;
    result.nis = nis;
    return result;
  }

  result.ok = true;
  result.reject = LegUpdateReject::kNone;
  result.nis = nis;
  result.residual = residual;
  result.dx = dx;
  result.gain = K;
  result.covariance = posterior;
  result.trace_before = P.trace();
  result.trace_after = posterior.trace();
  result.min_eigenvalue_after = min_eigen;
  return result;
}

}  // namespace research
