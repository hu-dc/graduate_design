#include "go2_leg_odometry/observation_manager.hpp"

#include <cmath>
#include <stdexcept>

namespace go2_leg_odometry {

ObservationManager::ObservationManager() : ObservationManager(Settings{}, TimeAlignmentParams{}) {}

ObservationManager::ObservationManager(Settings settings)
    : ObservationManager(settings, TimeAlignmentParams{}) {}

ObservationManager::ObservationManager(Settings settings, TimeAlignmentParams cache)
    : settings_(settings), cache_(cache) {
  if (!(settings_.max_age > 0.0) || settings_.max_age > 10.0) {
    throw std::invalid_argument("max_age must be in (0, 10]");
  }
  if (settings_.timeout < settings_.max_age) {
    throw std::invalid_argument("timeout must be >= max_age");
  }
  cache_.set_match_window(settings_.max_age);
}

void ObservationManager::reset() {
  cache_.reset();
  last_valid_time_ = 0.0;
  started_ = false;
  last_sequence_ = 0;
}

bool ObservationManager::submit(const LegVelocityObservation &observation) {
  if (!cache_.push(observation)) {
    ++rejected_;
    return false;
  }
  if (observation.valid) {
    last_valid_time_ = observation.timestamp;
    last_sequence_ = observation.sequence;
    started_ = true;
  }
  return true;
}

ObservationManager::Decision ObservationManager::fetch(double scan_time) const {
  Decision decision;
  if (!std::isfinite(scan_time)) {
    ++missed_;
    return decision;
  }
  if (started_) {
    decision.gap = scan_time - last_valid_time_;
    decision.stale = decision.gap > settings_.timeout;
  } else {
    decision.stale = true;
    decision.gap = 0.0;
  }
  const auto sample = cache_.match(scan_time);
  if (!sample.has_value()) {
    ++missed_;
    return decision;
  }
  decision.valid = true;
  decision.age = scan_time - sample->timestamp;
  decision.sequence = sample->sequence;
  ++delivered_;
  return decision;
}

std::optional<LegVelocityObservation> ObservationManager::observation(double scan_time) const {
  const auto decision = fetch(scan_time);
  if (!decision.valid) {
    return std::nullopt;
  }
  // fetch() counted the delivery; look the sample up without touching stats.
  return cache_.match(scan_time);
}

}  // namespace go2_leg_odometry
