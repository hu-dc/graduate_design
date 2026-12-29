#pragma once

#include "go2_leg_odometry/contact_state.hpp"
#include "go2_leg_odometry/kinematics.hpp"

#include <cstdint>
#include <limits>
#include <optional>

namespace go2_leg_odometry {

struct Settings {
  double engage_force = 23.0;
  double release_force = 17.0;
  double settle_time = 0.028;
  double contact_gap = 0.025;
  double huber_delta = 0.04;
  double force_saturation = 80.0;
  double confidence_time = 0.05;
  double force_rate_limit = 4000.0;
  double liftoff_hold = 0.020;
  bool restart_on_chatter = false;  // V0.1 legacy contact (replay only)
  void validate() const;
  ContactParams contact() const;
};

struct Observation {
  FootVectors foot_position;
  FootVectors foot_velocity;
  FootVectors candidate;
  std::array<bool, kLegCount> support{};
  std::array<double, kLegCount> contact_age{};
  std::array<ContactState, kLegCount> state{};
  std::array<double, kLegCount> force_rate{};  // dF/dt, N/s (backward difference)
  std::array<double, kLegCount> confidence{};
  std::array<double, kLegCount> final_weight{};
  std::array<Eigen::Vector3d, 4> velocity;  // K0, K1, K2, K3
  size_t support_count = 0;
  double multileg_rms = std::numeric_limits<double>::quiet_NaN();
  double disagreement = std::numeric_limits<double>::quiet_NaN();
};

class Estimator {
public:
  explicit Estimator(Go2Kinematics model, Settings settings = {});
  Observation step(int64_t stamp_ns, const Joints &q, const Joints &dq,
                   const Eigen::Vector3d &gyro_b,
                   const std::array<double, kLegCount> &force);
  Eigen::Matrix3d propagated_covariance(const Observation &observation, const Joints &q,
      const Joints &dq, const Eigen::Vector3d &omega, const Eigen::Matrix3d &bias_jacobian,
      const Eigen::Isometry3d &base_from_output, double gyro_sigma) const;
  void reset();

private:
  Go2Kinematics model_;
  Settings settings_;
  std::optional<int64_t> previous_stamp_;
  std::array<double, kLegCount> previous_force_;
  ContactBank contacts_;
};

Eigen::Vector3d velocity_at_imu(const Eigen::Vector3d &v_base,
                               const Eigen::Vector3d &omega_base,
                               const Eigen::Isometry3d &base_from_imu);

struct OdometryState {
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
  size_t segment;
};

class SegmentIntegrator {
public:
  explicit SegmentIntegrator(double max_gap);
  std::optional<OdometryState> step(int64_t ns, const Eigen::Vector3d &body_velocity,
                                    const Eigen::Quaterniond &world_from_body);
  void invalidate();

private:
  int64_t max_gap_;
  std::optional<int64_t> ns_;
  size_t segment_ = 0;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d previous_velocity_ = Eigen::Vector3d::Zero();
};

}  // namespace go2_leg_odometry
