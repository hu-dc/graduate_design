#pragma once

#include <deque>
#include <fstream>
#include <limits>
#include "common_lib.h"

namespace research {

class FrontendStartup {
public:
  enum class Phase { WaitSensor, Stability, Imu, Map, Validation, Running };
  struct Settings {
    double window = .8, gyro_rms = .045, gyro_mean = .12, acceleration_rms = .40;
    double gravity_error = .70, leg_speed = .08, timeout = 10., imu_gap = .040;
    int minimum_points = 60, valid_scans = 3;
  };
  void configure(const Settings &settings) {
    cfg_ = settings;
    if (!(cfg_.window > .15 && cfg_.timeout > cfg_.window && cfg_.imu_gap > 0. &&
        cfg_.gyro_rms > 0. && cfg_.gyro_mean > 0. && cfg_.acceleration_rms > 0. &&
        cfg_.gravity_error > 0. && cfg_.leg_speed > 0. && cfg_.minimum_points > 5 && cfg_.valid_scans > 0))
      throw std::invalid_argument("Invalid frontend startup settings");
  }
  void open(const std::filesystem::path &path) {
    stream_.open(path);
    if (!stream_) throw std::runtime_error("Unable to open frontend startup trace");
    stream_ << std::setprecision(15)
      << "t,attempt,phase,reason,n,span,gyro_rms,gyro_mean,acc_rms,acc_norm,leg_speed,matches,residual,gravity_x,gravity_y,gravity_z\n";
  }
  bool waiting() const { return phase_ == Phase::WaitSensor || phase_ == Phase::Stability; }
  bool running() const { return phase_ == Phase::Running; }
  bool validating() const { return phase_ == Phase::Validation; }
  Phase phase() const { return phase_; }
  double imuGap() const { return cfg_.imu_gap; }
  int minimumPoints() const { return cfg_.minimum_points; }
  void restart(double time,const char *reason) {
    change(time,Phase::WaitSensor,reason);
    ++attempt_;
    good_=0;
    imu_.clear();
    attempt_start_=time;
  }

  bool ingest(const MeasureGroup &meas, double leg_speed) {
    const double time = meas.lidar_end_time;
    leg_speed_ = leg_speed;
    if (!std::isfinite(attempt_start_)) attempt_start_ = time;
    for (const auto &imu : meas.imu) {
      const double stamp = rclcpp::Time(imu->header.stamp).seconds();
      const auto &a = imu->linear_acceleration;
      const auto &w = imu->angular_velocity;
      if (!Eigen::Vector3d(a.x,a.y,a.z).allFinite() || !Eigen::Vector3d(w.x,w.y,w.z).allFinite()) {
        imu_.clear();
        continue;
      }
      if (!imu_.empty() && stamp - tick(imu_.back()) > cfg_.imu_gap) imu_.clear();
      if (imu_.empty() || stamp > tick(imu_.back())) imu_.push_back(imu);
    }
    while (imu_.size()>1 && time - tick(imu_[1]) >= cfg_.window) imu_.pop_front();
    if (time-attempt_start_ >= cfg_.timeout) {
      restart(time,"timeout_retry");
      return false;
    }
    if (!meas.lidar || static_cast<int>(meas.lidar->size()) < cfg_.minimum_points || imu_.size()<2 ||
        time-tick(imu_.back())>cfg_.imu_gap) {
      change(time,Phase::WaitSensor,"sensor_coverage");
      return false;
    }
    phase_ = Phase::Stability;
    span_ = tick(imu_.back())-tick(imu_.front());
    if (span_ < cfg_.window-cfg_.imu_gap/2.) {
      record(time,"collecting");
      return false;
    }
    Eigen::Vector3d a = Eigen::Vector3d::Zero(), w = a;
    double a2=0.,w2=0.;
    for (const auto &imu : imu_) {
      const Eigen::Vector3d ai(imu->linear_acceleration.x,imu->linear_acceleration.y,imu->linear_acceleration.z);
      const Eigen::Vector3d wi(imu->angular_velocity.x,imu->angular_velocity.y,imu->angular_velocity.z);
      a+=ai; w+=wi; a2+=ai.squaredNorm(); w2+=wi.squaredNorm();
    }
    a/=imu_.size(); w/=imu_.size();
    acc_norm_=a.norm(); gyro_mean_=w.norm();
    acc_rms_=std::sqrt(std::max(0.,a2/imu_.size()-a.squaredNorm()));
    gyro_rms_=std::sqrt(std::max(0.,w2/imu_.size()-w.squaredNorm()));
    if (gyro_rms_>cfg_.gyro_rms || gyro_mean_>cfg_.gyro_mean || acc_rms_>cfg_.acceleration_rms ||
        std::abs(acc_norm_-9.81)>cfg_.gravity_error || (std::isfinite(leg_speed_) && leg_speed_>cfg_.leg_speed)) {
      record(time,"unstable");
      return false;
    }
    change(time,Phase::Imu,std::isfinite(leg_speed_) ? "stationary" : "stationary_imu_only");
    return true;
  }
  const auto &samples() const { return imu_; }
  void initialized(double time, const Eigen::Vector3d &gravity) {
    gravity_ = gravity;
    change(time,Phase::Map,"gravity_initialized");
    imu_.clear();
  }
  void mapReady(double time) { change(time,Phase::Validation,"map_seeded"); }
  bool validate(double time, int matches, double residual, bool numeric) {
    matches_=matches; residual_=residual;
    if (!numeric || matches<cfg_.minimum_points/2 || !std::isfinite(residual) || residual>.12) {
      restart(time,"validation_retry");
      return false;
    }
    if (++good_>=cfg_.valid_scans) change(time,Phase::Running,"validated");
    else record(time,"validation_scan");
    return true;
  }
  void gap(double time) { record(time,"imu_gap_rejected"); }

private:
  static double tick(const sensor_msgs::msg::Imu::ConstSharedPtr &imu) {
    return rclcpp::Time(imu->header.stamp).seconds();
  }
  void change(double time, Phase next,const char *why) { phase_=next; record(time,why); }
  void record(double time,const char *why) {
    if (!stream_.is_open()) return;
    stream_ << time << ',' << attempt_ << ',' << static_cast<int>(phase_) << ',' << why << ','
        << imu_.size() << ',' << span_ << ',' << gyro_rms_ << ',' << gyro_mean_ << ','
        << acc_rms_ << ',' << acc_norm_ << ',' << leg_speed_ << ',' << matches_ << ','
        << residual_ << ',' << gravity_.x() << ',' << gravity_.y() << ',' << gravity_.z() << '\n';
  }
  Settings cfg_;
  Phase phase_=Phase::WaitSensor;
  std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_;
  std::ofstream stream_;
  double attempt_start_=std::numeric_limits<double>::quiet_NaN();
  double span_=0., gyro_rms_=0., gyro_mean_=0., acc_rms_=0., acc_norm_=0.;
  double leg_speed_=0.,residual_=0.;
  int matches_=0,attempt_=0,good_=0;
  Eigen::Vector3d gravity_=Eigen::Vector3d::Zero();
};

}  // namespace research
