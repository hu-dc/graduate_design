#pragma once

#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Core>

namespace go2_leg_odometry {

/// One body-frame velocity observation, tagged with the device time it refers to.
///
/// `velocity_imu` is expressed in the IMU frame at the IMU origin, `covariance`
/// is the matching 3x3 covariance. `valid` is the K4 decision; invalid samples
/// are still cached so that the observation manager can diagnose why a scan had
/// no usable measurement.
struct LegVelocityObservation {
  double timestamp{0.0};
  uint64_t sequence{0};
  Eigen::Vector3d velocity_imu{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity()};
  double confidence{0.0};
  double effective_support{0.0};
  int support_count{0};
  bool valid{false};
  uint8_t reject_reason{0};
};

struct TimeAlignmentParams {
  /// How long a sample may live in the cache at all.
  double cache_seconds{1.5};
  /// Largest |t_scan - t_sample| accepted as the same instant.
  double match_window{0.005};
  /// A sample older than this is never served, even inside a match window.
  double max_age{0.05};
};

/// Time base for the leg observation stream.
///
/// The rules implemented here are the ones fixed in week 8 day 2:
///   * a repeated device tick is dropped (no double integration),
///   * time going backwards means a device restart: cache and state are cleared,
///   * out of order samples older than the newest one are dropped,
///   * samples older than `cache_seconds` are evicted,
///   * matching never reuses a sample outside `match_window` and never
///     interpolates across an invalid observation.
class ObservationCache {
 public:
  explicit ObservationCache(TimeAlignmentParams params = {});

  void reset();
  bool push(const LegVelocityObservation &observation);
  std::optional<LegVelocityObservation> match(double target_time) const;

  size_t size() const { return buffer_.size(); }
  bool empty() const { return buffer_.empty(); }
  uint64_t dropped() const { return dropped_; }
  uint64_t restarts() const { return restarts_; }
  const TimeAlignmentParams &params() const { return params_; }
  void set_match_window(double seconds);

 private:
  void evict(double newest);

  TimeAlignmentParams params_;
  std::deque<LegVelocityObservation> buffer_;
  double last_stamp_{0.0};
  bool started_{false};
  uint64_t dropped_{0};
  uint64_t restarts_{0};
};

/// Returns true when `covariance` is finite, symmetric within `tolerance` and
/// positive definite.
bool is_valid_covariance(const Eigen::Matrix3d &covariance, double tolerance = 1e-9);

}  // namespace go2_leg_odometry
