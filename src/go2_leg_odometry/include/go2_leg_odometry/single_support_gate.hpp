#pragma once

#include "go2_leg_odometry/contact_state.hpp"

#include <Eigen/Core>

#include <array>
#include <cstdint>
#include <limits>

namespace go2_leg_odometry {

// Why an observation was accepted or rejected (Week 8 Day 1 diagnostics).
enum class RejectReason : std::uint8_t {
  kAccepted = 0,
  kNoSupport = 1,          // no leg provides a support candidate
  kSingleUnsettled = 2,    // single support, leg has not settled yet
  kSingleJump = 3,         // single support, speed jumped against the reference
  kTransition = 4,         // touchdown / liftoff transition on a supporting leg
  kNotFinite = 5,          // K3 velocity is not finite
  kNotInitialized = 6,     // node is not ready yet (startup / input dropout)
  kContactUnstable = 7,    // no settled support leg for the current observation
};

struct K4Settings {
  double age_min = 0.12;       // s of settled contact required for a single leg
  double speed_jump = 0.25;    // m/s, single-leg frame-to-frame continuity limit
  double stale_window = 0.25;  // s, continuity reference expiry / re-anchor

  void validate() const;
};

struct K4Decision {
  bool valid = false;
  RejectReason reason = RejectReason::kNoSupport;
  std::array<bool, 4> support{};
  int support_count = 0;
  int region = 0;  // 0 multi-leg, 1 single-leg, 2 transition, 3 no support
  bool single = false;
  bool settled = false;
  bool any_touch = false;
  double single_age = 0.0;                       // age of the supporting leg
  double reference_age = std::numeric_limits<double>::infinity();
  double jump = std::numeric_limits<double>::infinity();  // |v - reference|
};

// K4 single-support gate (Week 7 Day 5, final version with stale re-anchoring).
//
// * multi-leg frames always refresh the continuity reference;
// * a single leg is accepted only when settled (age >= age_min, STANCE, no
//   touchdown/liftoff on any supporting leg) and continuous with that
//   reference;
// * when the reference is older than `stale_window` it is re-anchored instead
//   of rejecting every following single-leg frame (the 2.49 s dropout bug).
class SingleSupportGate {
 public:
  explicit SingleSupportGate(K4Settings settings = {}) : settings_(settings) {}

  K4Decision update(double t, const Eigen::Vector3d &velocity_k3, bool velocity_finite,
                    const std::array<bool, 4> &support,
                    const std::array<ContactState, 4> &state,
                    const std::array<double, 4> &age);

  void reset();
  const K4Settings &settings() const { return settings_; }

 private:
  K4Settings settings_;
  bool has_reference_ = false;
  Eigen::Vector3d reference_velocity_ = Eigen::Vector3d::Zero();
  double reference_time_ = -1e9;
};

}  // namespace go2_leg_odometry
