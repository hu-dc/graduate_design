#include "leg_shadow.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include "go2_leg_odometry/msg/leg_velocity.hpp"

namespace go2_leg_odometry_exp {
namespace {
Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}
}  // namespace

LegShadow::LegShadow(rclcpp::Node *node, const Config &config) : config_(config) {
  if (!config_.enabled) {
    return;
  }
  if (!std::isfinite(config_.max_time_difference) || config_.max_time_difference < 0.0) {
    throw std::invalid_argument("Invalid leg shadow time window");
  }
  if (!config_.csv_path.empty()) {
    csv_ = std::fopen(config_.csv_path.c_str(), "w");
    if (csv_ != nullptr) {
      std::fprintf(csv_,
                   "t,obs_seq,dt_ms,zx,zy,zz,hx,hy,hz,nux,nuy,nuz,"
                   "cov_xx,cov_yy,cov_zz,sigma_pred,nis,valid,reason,support,n_eff,"
                   "scan_id,duplicate_scans,obs_ns,association\n");
    } else {
      RCLCPP_ERROR(node->get_logger(), "cannot open %s", config_.csv_path.c_str());
    }
  }
  if (config_.subscribe) {
    subscription_ = node->create_subscription<go2_leg_odometry::msg::LegVelocity>(
        config_.topic, rclcpp::SensorDataQoS().keep_last(128),
        [this](const go2_leg_odometry::msg::LegVelocity::ConstSharedPtr msg) { observe(*msg); });
  }
  RCLCPP_INFO(node->get_logger(), "leg shadow mode on %s (shadow=%d)", config_.topic.c_str(),
              static_cast<int>(config_.shadow_mode));
}

LegShadow::~LegShadow() {
  if (csv_ != nullptr) {
    std::fclose(csv_);
  }
}

void LegShadow::observe(const go2_leg_odometry::msg::LegVelocity &msg) {
  const int64_t stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
  if (!observations_.empty() && stamp < observations_.rbegin()->first - 500'000'000) {
    observations_.clear();
    last_used_stamp_.reset();
    last_scan_time_ = std::numeric_limits<double>::quiet_NaN();
  }
  if (observations_.try_emplace(stamp, Observation{msg, sequence_ + 1}).second) {
    ++sequence_;
  }
  const auto oldest = observations_.rbegin()->first - 500'000'000;
  observations_.erase(observations_.begin(), observations_.lower_bound(oldest));
}

void LegShadow::evaluate(const Eigen::Matrix3d &rotation_wi, const Eigen::Vector3d &velocity_w,
                         const Eigen::Matrix<double, 23, 23> &cov, double lidar_end_time) {
  if (!config_.enabled || !config_.shadow_mode || !std::isfinite(lidar_end_time)) return;
  if (lidar_end_time == last_scan_time_) {
    ++duplicate_scans_;
    return;
  }
  last_scan_time_ = lidar_end_time;
  ++scan_id_;
  const int64_t scan_stamp = std::llround(lidar_end_time * 1e9);
  const int64_t limit = std::llround(config_.max_time_difference * 1e9);
  auto nearest = observations_.lower_bound(scan_stamp);
  if (nearest != observations_.begin()) {
    const auto earlier = std::prev(nearest);
    if (nearest == observations_.end() || scan_stamp - earlier->first <= nearest->first - scan_stamp) {
      nearest = earlier;
    }
  }
  const bool found = nearest != observations_.end();
  const int64_t stamp = found ? nearest->first : -1;
  const bool simultaneous = found && std::abs(scan_stamp - stamp) <= limit;
  const auto *sample = simultaneous ? &nearest->second : nullptr;
  const bool unique = sample && (!config_.reject_stale || !last_used_stamp_ || stamp > *last_used_stamp_);
  if (unique) last_used_stamp_ = stamp;
  const bool frame_ok = unique && (config_.frame.empty() ||
                                   sample->message.header.frame_id == config_.frame);
  const auto *observation = frame_ok ? &sample->message : nullptr;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const Eigen::Matrix3d &rotation = rotation_wi;
  const Eigen::Vector3d predicted = rotation.transpose() * velocity_w;
  Eigen::Vector3d measured = Eigen::Vector3d::Constant(nan);
  Eigen::Matrix3d observation_cov = Eigen::Matrix3d::Constant(nan);
  if (observation) {
    measured = Eigen::Vector3d(observation->velocity.x, observation->velocity.y, observation->velocity.z);
    using RowMajorCov = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    observation_cov = Eigen::Map<const RowMajorCov>(observation->covariance.data());
  }
  const bool valid = observation && (observation->valid || !config_.use_k4_gate) &&
                     measured.allFinite() && observation_cov.allFinite() &&
                     (observation_cov.diagonal().array() > 0.0).all();
  if (!valid) {
    measured.setConstant(nan);
    observation_cov.setConstant(nan);
  }
  const Eigen::Vector3d innovation = measured - predicted;
  const char *association = !simultaneous ? "outside_window" : !unique ? "reused" :
                            !frame_ok ? "wrong_frame" : "matched";
  const double dt_ms = found ? (scan_stamp - stamp) * 1e-6 : nan;

  double nis = nan;
  if (valid) {
    Eigen::Matrix<double, 3, 23> H = Eigen::Matrix<double, 3, 23>::Zero();
    H.block<3, 3>(0, 3) = -skew(predicted);
    H.block<3, 3>(0, 12) = -rotation.transpose();
    const Eigen::Matrix3d innovation_cov = H * cov * H.transpose() + observation_cov;
    Eigen::LDLT<Eigen::Matrix3d> solver(innovation_cov);
    if (solver.info() == Eigen::Success && solver.isPositive()) {
      nis = innovation.dot(solver.solve(innovation));
    }
    ++accepted_;
  } else {
    ++skipped_;
  }

  if (csv_ != nullptr) {
    std::fprintf(csv_,
                 "%.9f,%llu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                 "%.12f,%.12f,%.12f,%.9f,%.6f,%d,%u,%d,%.4f,%llu,%llu,%lld,%s\n",
                 lidar_end_time, static_cast<unsigned long long>(sample ? sample->sequence : 0), dt_ms,
                 measured.x(), measured.y(), measured.z(), predicted.x(), predicted.y(),
                 predicted.z(), innovation.x(), innovation.y(), innovation.z(),
                 observation_cov(0, 0), observation_cov(1, 1), observation_cov(2, 2),
                 observation ? observation->sigma : nan, nis, valid ? 1 : 0,
                 observation ? static_cast<unsigned>(observation->reject_reason) : 255,
                 observation ? observation->support_count : 0,
                 observation ? observation->effective_support : nan,
                 static_cast<unsigned long long>(scan_id_),
                 static_cast<unsigned long long>(duplicate_scans_), static_cast<long long>(stamp),
                 association);
  }
}

uint64_t LegShadow::accepted() const { return accepted_; }
uint64_t LegShadow::skipped() const { return skipped_; }

}  // namespace go2_leg_odometry_exp
