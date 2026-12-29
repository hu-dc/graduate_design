#pragma once

#include <cstdint>

#include "go2_leg_odometry/time_alignment.hpp"

namespace go2_leg_odometry {

/// Decides whether a scan end time has a usable leg velocity observation.
///
/// The manager never invents a measurement: when the stream is missing, late or
/// rejected, the caller gets `std::nullopt` and must skip the leg update and
/// fall back to the normal lidar-inertial estimate. It also keeps the restart
/// and stale-reference rules of the observation cache.
class ObservationManager {
 public:
  struct Settings {
    double max_age{0.05};        ///< A sample older than this is not a measurement.
    double timeout{0.25};        ///< After this long without a valid sample the gate is "stale".
    std::size_t window{0};       ///< Unused cache depth, kept for the config file.
  };

  struct Decision {
    bool valid{false};
    bool stale{false};      ///< No valid sample for longer than `timeout`.
    double age{0.0};        ///< scan_time - sample_time, valid only when `valid`.
    double gap{0.0};        ///< Seconds since the last valid sample.
    uint64_t sequence{0};
  };

  ObservationManager();
  explicit ObservationManager(Settings settings);
  ObservationManager(Settings settings, TimeAlignmentParams cache);

  void reset();
  bool submit(const LegVelocityObservation &observation);

  /// `scan_time` is the time of the state that wants a velocity observation.
  Decision fetch(double scan_time) const;

  /// Convenience wrapper returning the observation when the decision is valid.
  std::optional<LegVelocityObservation> observation(double scan_time) const;

  const ObservationCache &cache() const { return cache_; }
  uint64_t rejected() const { return rejected_; }
  uint64_t delivered() const { return delivered_; }
  uint64_t missed() const { return missed_; }

 private:
  Settings settings_;
  ObservationCache cache_;
  double last_valid_time_{0.0};
  bool started_{false};
  uint64_t last_sequence_{0};
  mutable uint64_t rejected_{0};
  mutable uint64_t delivered_{0};
  mutable uint64_t missed_{0};
};

}  // namespace go2_leg_odometry
