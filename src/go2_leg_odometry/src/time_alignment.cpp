#include "go2_leg_odometry/time_alignment.hpp"

#include <cmath>
#include <stdexcept>

#include <Eigen/Eigenvalues>

namespace go2_leg_odometry {

namespace {
constexpr double kTimeEpsilon = 1e-9;
}

ObservationCache::ObservationCache(TimeAlignmentParams params) : params_(params) {
  if (!(params_.cache_seconds > 0.0) || !(params_.cache_seconds <= 60.0)) {
    throw std::invalid_argument("cache_seconds must be in (0, 60]");
  }
  if (!(params_.match_window >= 0.0) || params_.match_window > params_.cache_seconds) {
    throw std::invalid_argument("match_window must be in [0, cache_seconds]");
  }
  if (!(params_.max_age >= params_.match_window) || params_.max_age > params_.cache_seconds) {
    throw std::invalid_argument("max_age must be in [match_window, cache_seconds]");
  }
}

void ObservationCache::reset() {
  buffer_.clear();
  last_stamp_ = 0.0;
  started_ = false;
}

void ObservationCache::set_match_window(double seconds) {
  if (!(seconds >= 0.0) || seconds > params_.cache_seconds) {
    throw std::invalid_argument("match_window out of range");
  }
  params_.match_window = seconds;
  if (params_.max_age < params_.match_window) {
    params_.max_age = params_.match_window;
  }
}

void ObservationCache::evict(double newest) {
  while (!buffer_.empty() && (newest - buffer_.front().timestamp) > params_.cache_seconds) {
    buffer_.pop_front();
  }
}

bool ObservationCache::push(const LegVelocityObservation &observation) {
  const double t = observation.timestamp;
  if (!std::isfinite(t)) {
    ++dropped_;
    return false;
  }
  if (started_) {
    if (std::fabs(t - last_stamp_) <= kTimeEpsilon) {
      // Repeated device tick: never integrate the same measurement twice.
      ++dropped_;
      return false;
    }
    if (t < last_stamp_ - kTimeEpsilon) {
      // Time went backwards: treat as a device restart, forget everything.
      reset();
      ++restarts_;
    } else if (!buffer_.empty() && t < buffer_.back().timestamp - kTimeEpsilon) {
      // Local disorder: keep the stream monotonic, drop the late sample.
      ++dropped_;
      return false;
    }
  }
  if (!buffer_.empty()) {
    evict(t);
  }
  buffer_.push_back(observation);
  last_stamp_ = t;
  started_ = true;
  return true;
}

std::optional<LegVelocityObservation> ObservationCache::match(double target_time) const {
  if (buffer_.empty() || !std::isfinite(target_time)) {
    return std::nullopt;
  }
  const LegVelocityObservation *best = nullptr;
  double best_dt = params_.match_window + 1e-12;
  for (const auto &sample : buffer_) {
    const double dt = std::fabs(sample.timestamp - target_time);
    if (dt < best_dt) {
      best_dt = dt;
      best = &sample;
    }
  }
  if (best == nullptr) {
    return std::nullopt;
  }
  // Never hand out a measurement that was rejected by K4, and never serve a
  // sample that is older than max_age relative to the scan.
  if (!best->valid) {
    return std::nullopt;
  }
  if (target_time - best->timestamp > params_.max_age) {
    return std::nullopt;
  }
  return *best;
}

bool is_valid_covariance(const Eigen::Matrix3d &covariance, double tolerance) {
  if (!covariance.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d asymmetry = covariance - covariance.transpose();
  if (asymmetry.cwiseAbs().maxCoeff() > tolerance) {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  return solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() > 0.0;
}

}  // namespace go2_leg_odometry
