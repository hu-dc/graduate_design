#pragma once

#include <optional>
#include <cstdint>
#include <Eigen/Geometry>

#include "leg_fusion_update.hpp"
#include "IKFoM_toolkit/mtk/types/S2.hpp"

namespace research {

/// Right-multiplicative SO(3) and IKFoM S² transport after a boxplus injection.
template <typename State>
Matrix23d legResetJacobian(State before, State after, const Vector23d &dx) {
  Matrix23d reset = Matrix23d::Identity();
  const MTK::vect<3, double> rotation(dx.segment<3>(3));
  const MTK::vect<3, double> extrinsics(dx.segment<3>(6));
  reset.block<3, 3>(3, 3) = MTK::A_matrix(rotation).transpose();
  reset.block<3, 3>(6, 6) = MTK::A_matrix(extrinsics).transpose();
  Eigen::Matrix<double, 3, 2> to_cartesian;
  Eigen::Matrix<double, 2, 3> to_tangent;
  Eigen::Matrix<double, 3, 2> basis;
  before.grav.S2_Bx(basis);
  const MTK::vect<3, double> gravity_rotation(basis * dx.tail<2>());
  const double angle = gravity_rotation.norm();
  const Eigen::Matrix3d sphere_rotation = angle == 0.
      ? Eigen::Matrix3d::Identity().eval()
      : Eigen::AngleAxisd(angle, gravity_rotation / angle).toRotationMatrix();
  to_cartesian = -sphere_rotation * skew(before.grav.get_vect()) *
                 MTK::A_matrix(gravity_rotation).transpose() * basis;
  after.S2_Nx_yy(to_tangent, 21);
  reset.block<2, 2>(21, 21) = to_tangent * to_cartesian;
  return reset;
}

template <typename State>
bool validateLegCandidate(const State &state) {
  const auto unit_quaternion = [](const auto &q) {
    return q.coeffs().allFinite() && std::abs(q.squaredNorm() - 1.0) < 1e-6;
  };
  return state.pos.allFinite() && state.vel.allFinite() &&
         state.bg.allFinite() && state.ba.allFinite() && state.offset_T_L_I.allFinite() &&
         state.grav.get_vect().allFinite() &&
         std::abs(state.grav.get_vect().norm() - state.grav.length) < 1e-8 &&
         unit_quaternion(state.rot) && unit_quaternion(state.offset_R_L_I);
}

inline bool validateLegPosterior(const Matrix23d &p, double &minimum) {
  if (!p.allFinite() || !p.isApprox(p.transpose(), 1e-10)) return false;
  Eigen::SelfAdjointEigenSolver<Matrix23d> eigen(p, Eigen::EigenvaluesOnly);
  if (eigen.info() != Eigen::Success) return false;
  minimum = eigen.eigenvalues().minCoeff();
  return minimum >= -1e-9;
}

/// Counts reliable scan-end samples after a gap, independently of decimation.
class LegSchedule {
 public:
  LegSchedule(int stride, int required, double scale) :
      stride_(stride), required_(required), scale_(scale) {}

  void reset() {
    last_ready_.reset();
    consecutive_ = 0;
    committed_since_gap_ = 0;
    recovering_ = false;
  }

  bool eligible(uint64_t scan, double time, bool reliable) {
    if (last_ready_ && time - *last_ready_ > .15 && !recovering_) {
      consecutive_ = 0;
      committed_since_gap_ = 0;
      recovering_ = true;
    }
    if (!reliable) {
      consecutive_ = 0;
      return false;
    }
    last_ready_ = time;
    if (consecutive_ < required_) ++consecutive_;
    return (scan - 1) % stride_ == 0 && (!recovering_ || consecutive_ >= required_);
  }

  double covarianceScale() const {
    return recovering_ ? 1. + (scale_ - 1.) * std::exp(-committed_since_gap_ / 2.) : 1.;
  }

  void commit() {
    if (recovering_ && ++committed_since_gap_ >= 12) recovering_ = false;
  }

 private:
  uint64_t stride_;
  int required_;
  double scale_;
  std::optional<double> last_ready_;
  int consecutive_{0};
  int committed_since_gap_{0};
  bool recovering_{false};
};

}  // namespace research
