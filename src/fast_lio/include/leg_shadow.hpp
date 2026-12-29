#pragma once

#include <cstdio>
#include <limits>
#include <map>
#include <optional>
#include <memory>
#include <string>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include "go2_leg_odometry/msg/leg_velocity.hpp"

namespace go2_leg_odometry_exp {

/// Shadow evaluation of the kinematic leg velocity inside FAST-LIO2.
///
/// The class only reads the predicted state and covariance. It never writes to
/// the filter, the map or the published odometry, so enabling it cannot change
/// the SLAM result by construction. Every scan writes one CSV row with the
/// innovation, the NIS and the observation metadata for the week 8 analysis.
class LegShadow {
 public:
  struct Config {
    bool enabled{false};
    bool shadow_mode{true};
    std::string topic{"/go2_leg_odometry/observation"};
    std::string csv_path;
    double max_time_difference{0.005};
    bool use_k4_gate{true};
    bool reject_stale{true};
    bool subscribe{true};
    std::string frame;
  };

  LegShadow(rclcpp::Node *node, const Config &config);
  ~LegShadow();

  /// Evaluate one scan. `lidar_end_time` is the scan end in the same clock as
  /// the observation stamps (seconds).
  void evaluate(const Eigen::Matrix3d &rotation_wi, const Eigen::Vector3d &velocity_w,
                const Eigen::Matrix<double, 23, 23> &cov, double lidar_end_time);

  void observe(const go2_leg_odometry::msg::LegVelocity &msg);

  uint64_t accepted() const;
  uint64_t skipped() const;

 private:
  struct Observation {
    go2_leg_odometry::msg::LegVelocity message;
    uint64_t sequence;
  };

  Config config_;
  rclcpp::Subscription<go2_leg_odometry::msg::LegVelocity>::SharedPtr subscription_;
  std::FILE *csv_{nullptr};
  std::map<int64_t, Observation> observations_;
  std::optional<int64_t> last_used_stamp_;
  uint64_t sequence_{0};
  uint64_t accepted_{0};
  uint64_t skipped_{0};
  uint64_t scan_id_{0};
  uint64_t duplicate_scans_{0};
  double last_scan_time_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace go2_leg_odometry_exp
