#include "go2_leg_odometry/contact_state.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace go2_leg_odometry {

void ContactParams::validate() const {
  if (!(engage_force > 0.0)) throw std::invalid_argument("engage_force must be positive");
  if (!(release_force >= 0.0 && release_force < engage_force))
    throw std::invalid_argument("release_force must be in [0, engage_force)");
  if (!(settle_time >= 0.0)) throw std::invalid_argument("settle_time must be non-negative");
  if (!(contact_gap >= 0.0)) throw std::invalid_argument("contact_gap must be non-negative");
  if (!(liftoff_hold >= 0.0)) throw std::invalid_argument("liftoff_hold must be non-negative");
}

void FootContact::reset() {
  contact_ = false;
  started_ = false;
  start_ = 0.0;
  last_drop_ = -1e9;
  age_ = 0.0;
  since_drop_ = -1e9;
  state_ = ContactState::kSwing;
}

void FootContact::step(double t, double force) {
  if (contact_ && force < params_.release_force) {
    contact_ = false;
    last_drop_ = t;
  }
  if (!contact_ && force > params_.engage_force) {
    if (!params_.restart_on_chatter && started_ && (t - last_drop_) < params_.contact_gap) {
      // chatter: re-engage without restarting the contact age
    } else {
      start_ = t;
      started_ = true;
    }
    contact_ = true;
  }
  if (contact_) {
    age_ = t - start_;
    state_ = age_ < params_.settle_time ? ContactState::kTouchdown : ContactState::kStance;
  } else {
    age_ = 0.0;
    state_ = (t - last_drop_) < params_.liftoff_hold ? ContactState::kLiftoff
                                                     : ContactState::kSwing;
  }
  since_drop_ = t - last_drop_;
}

void ContactBank::reset() {
  for (auto &foot : feet_) foot.reset();
}

void ContactBank::step(double t, const std::array<double, 4> &force) {
  for (size_t i = 0; i < feet_.size(); ++i) feet_[i].step(t, force[i]);
}

std::array<ContactState, 4> ContactBank::states() const {
  std::array<ContactState, 4> out{};
  for (size_t i = 0; i < feet_.size(); ++i) out[i] = feet_[i].state();
  return out;
}

std::array<double, 4> ContactBank::ages() const {
  std::array<double, 4> out{};
  for (size_t i = 0; i < feet_.size(); ++i) out[i] = feet_[i].age();
  return out;
}

std::array<bool, 4> ContactBank::contact() const {
  std::array<bool, 4> out{};
  for (size_t i = 0; i < feet_.size(); ++i) out[i] = feet_[i].contact();
  return out;
}

}  // namespace go2_leg_odometry
