#pragma once

#include <array>
#include <cstddef>

namespace go2_leg_odometry {

// Contact state machine states (Week 7 Day 5 of the research plan).
enum class ContactState : int {
  kSwing = 0,
  kTouchdown = 1,
  kStance = 2,
  kLiftoff = 3,
};

struct ContactParams {
  double engage_force = 23.0;   // N, rising edge
  double release_force = 17.0;  // N, falling edge (hysteresis)
  double settle_time = 0.028;   // s, minimum contact age for a settled stance
  double contact_gap = 0.025;   // s, chatter bridge: re-engage keeps the age
  double liftoff_hold = 0.020;  // s, post-drop window reported as LIFTOFF
  // V0.1 reproduces the Week 7 reference: every dropout restarts the age.
  bool restart_on_chatter = false;

  void validate() const;
};

// One foot's hysteresis + settle-time contact tracker.
//
// The transition table is identical to the Week 7 Python reference
// (`week07/scripts/w7lib.py::contact_states`), which was verified frame for
// frame against the V0.1 node support flag (agreement 1.0000).
class FootContact {
 public:
  explicit FootContact(ContactParams params = {}) : params_(params) {}

  void reset();
  void step(double t, double force);

  bool contact() const { return contact_; }
  double age() const { return age_; }
  double since_drop() const { return since_drop_; }
  ContactState state() const { return state_; }

 private:
  ContactParams params_;
  bool contact_ = false;
  bool started_ = false;
  double start_ = 0.0;
  double last_drop_ = -1e9;
  double age_ = 0.0;
  double since_drop_ = -1e9;
  ContactState state_ = ContactState::kSwing;
};

class ContactBank {
 public:
  explicit ContactBank(ContactParams params = {}) : params_(params) {
    for (auto &foot : feet_) foot = FootContact(params_);
  }

  void reset();
  void step(double t, const std::array<double, 4> &force);

  const FootContact &foot(size_t i) const { return feet_[i]; }
  std::array<ContactState, 4> states() const;
  std::array<double, 4> ages() const;
  std::array<bool, 4> contact() const;

 private:
  ContactParams params_;
  std::array<FootContact, 4> feet_;
};

}  // namespace go2_leg_odometry
