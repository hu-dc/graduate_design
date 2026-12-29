#include "go2_leg_odometry/single_support_gate.hpp"

#include <cmath>
#include <stdexcept>

namespace go2_leg_odometry {

void K4Settings::validate() const {
  if (!(age_min >= 0.0)) throw std::invalid_argument("k4 age_min must be non-negative");
  if (!(speed_jump > 0.0)) throw std::invalid_argument("k4 speed_jump must be positive");
  if (!(stale_window > 0.0)) throw std::invalid_argument("k4 stale_window must be positive");
}

void SingleSupportGate::reset() {
  has_reference_ = false;
  reference_velocity_.setZero();
  reference_time_ = -1e9;
}

K4Decision SingleSupportGate::update(double t, const Eigen::Vector3d &velocity_k3,
                                     bool velocity_finite,
                                     const std::array<bool, 4> &support,
                                     const std::array<ContactState, 4> &state,
                                     const std::array<double, 4> &age) {
  K4Decision d;
  d.support = support;

  int n_sup = 0;
  bool any_touch = false;
  bool settled_leg = false;
  double settled_age = 0.0;
  for (size_t i = 0; i < support.size(); ++i) {
    if (!support[i]) continue;
    ++n_sup;
    const bool touch = state[i] == ContactState::kTouchdown || state[i] == ContactState::kLiftoff;
    any_touch = any_touch || touch;
    if (state[i] == ContactState::kStance && age[i] >= settings_.age_min) {
      settled_leg = true;
      settled_age = age[i];
    }
  }
  d.support_count = n_sup;
  d.single = n_sup == 1;
  d.any_touch = any_touch;
  d.region = n_sup == 0 ? 3 : (d.single ? 1 : (any_touch ? 2 : 0));
  d.settled = d.single && settled_leg && !any_touch;
  if (d.single) d.single_age = settled_age;

  d.reference_age = t - reference_time_;
  bool jump_ok = true;
  if (d.settled) {
    if (has_reference_ && d.reference_age <= settings_.stale_window) {
      d.jump = (velocity_k3 - reference_velocity_).norm();
      jump_ok = d.jump <= settings_.speed_jump;
    }
    if (jump_ok) {
      reference_velocity_ = velocity_k3;
      reference_time_ = t;
      has_reference_ = true;
    }
  } else if (d.single) {
    jump_ok = false;
  } else if (velocity_finite) {
    // multi-leg frames refresh the reference even during a transition
    reference_velocity_ = velocity_k3;
    reference_time_ = t;
    has_reference_ = true;
    d.reference_age = 0.0;
  }

  if (!velocity_finite) {
    d.valid = false;
    d.reason = RejectReason::kNotFinite;
  } else if (n_sup == 0) {
    d.valid = false;
    d.reason = RejectReason::kNoSupport;
  } else if (any_touch) {
    d.valid = false;
    d.reason = RejectReason::kTransition;
  } else if (d.single && !d.settled) {
    d.valid = false;
    d.reason = RejectReason::kSingleUnsettled;
  } else if (d.single && !jump_ok) {
    d.valid = false;
    d.reason = RejectReason::kSingleJump;
  } else {
    d.valid = true;
    d.reason = RejectReason::kAccepted;
  }
  return d;
}

}  // namespace go2_leg_odometry
