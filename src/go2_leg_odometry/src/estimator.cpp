#include "go2_leg_odometry/estimator.hpp"
#include "go2_leg_odometry/velocity_transform.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace go2_leg_odometry {
namespace {

using Weights = std::array<double, kLegCount>;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

Eigen::Vector3d weighted_mean(const FootVectors &value, const Weights &weight) {
  Eigen::Vector3d total = Eigen::Vector3d::Zero();
  double sum = 0.;
  for (size_t i = 0; i < kLegCount; ++i) {
    if (weight[i] > 0.) {
      total += weight[i] * value[i];
      sum += weight[i];
    }
  }
  if (sum == 0.) {
    return Eigen::Vector3d::Constant(kNaN);
  }
  return total / sum;
}

Eigen::Vector3d huber(const FootVectors &value, const Weights &base, double delta,
                     Weights &weight) {
  Eigen::Vector3d center = weighted_mean(value, base);
  for (int iter = 0; iter < 20; ++iter) {
    for (size_t i = 0; i < kLegCount; ++i) {
      if (base[i] > 0.) {
        const double distance = (value[i] - center).norm();
        weight[i] = base[i] * std::min(1., delta / std::max(distance, 1e-12));
      } else {
        weight[i] = 0.;
      }
    }
    const Eigen::Vector3d next = weighted_mean(value, weight);
    const double step = (next - center).norm();
    center = next;
    if (step < 1e-6) {
      break;
    }
  }
  return center;
}

}  // namespace

ContactParams Settings::contact() const {
  ContactParams params;
  params.engage_force = engage_force;
  params.release_force = release_force;
  params.settle_time = settle_time;
  params.contact_gap = contact_gap;
  params.liftoff_hold = liftoff_hold;
  params.restart_on_chatter = restart_on_chatter;
  return params;
}

void Settings::validate() const {
  if (!std::isfinite(engage_force) || !std::isfinite(release_force) ||
      !std::isfinite(settle_time) || !std::isfinite(contact_gap) ||
      !std::isfinite(huber_delta) || !std::isfinite(force_saturation) ||
      !std::isfinite(confidence_time) || !std::isfinite(force_rate_limit) ||
      !std::isfinite(liftoff_hold) || liftoff_hold < 0. ||
      release_force <= 0. || engage_force < release_force || settle_time < 0. ||
      contact_gap <= 0. || huber_delta <= 0. || force_saturation <= 0. ||
      confidence_time <= 0. || force_rate_limit <= 0.) {
    throw std::invalid_argument("Invalid contact or Huber parameters");
  }
}

Estimator::Estimator(Go2Kinematics model, Settings settings)
    : model_(std::move(model)), settings_(settings), contacts_(settings.contact()) {
  settings_.validate();
  reset();
}

void Estimator::reset() {
  previous_stamp_.reset();
  previous_force_.fill(kNaN);
  contacts_.reset();
}

Observation Estimator::step(int64_t ns, const Joints &q, const Joints &dq,
                            const Eigen::Vector3d &gyro, const Weights &force) {
  if (previous_stamp_ && (ns <= *previous_stamp_ ||
                          (ns - *previous_stamp_) * 1e-9 > settings_.contact_gap)) {
    reset();
  }
  const double dt = previous_stamp_ ? (ns - *previous_stamp_) * 1e-9 : 0.;
  const double t = ns * 1e-9;
  contacts_.step(t, force);
  Observation out;
  out.velocity.fill(Eigen::Vector3d::Constant(kNaN));
  Weights unit{}, force_weight{}, huber_unit{};
  for (size_t i = 0; i < kLegCount; ++i) {
    const auto foot = model_.foot(i, q);
    out.foot_position[i] = foot.position;
    out.foot_velocity[i] = foot.jacobian * dq.segment<3>(3 * i);
    out.candidate[i] = -out.foot_velocity[i] - gyro.cross(foot.position);

    out.contact_age[i] = contacts_.foot(i).age();
    out.state[i] = contacts_.foot(i).state();
    const bool supported = contacts_.foot(i).contact() &&
                           out.contact_age[i] >= settings_.settle_time &&
                           out.candidate[i].allFinite();
    out.support[i] = supported;
    if (!supported) {
      continue;
    }
    ++out.support_count;
    unit[i] = 1.;
    force_weight[i] = force[i];
    const double slope = dt > 0. && std::isfinite(previous_force_[i])
        ? std::abs((force[i] - previous_force_[i]) / dt)
        : settings_.force_rate_limit;
    out.force_rate[i] = dt > 0. && std::isfinite(previous_force_[i]) && std::isfinite(force[i])
        ? (force[i] - previous_force_[i]) / dt
        : 0.;
    out.confidence[i] = std::clamp(force[i] / settings_.force_saturation, .1, 1.) *
        std::clamp(out.contact_age[i] / settings_.confidence_time, .1, 1.) *
        std::min(1., settings_.force_rate_limit / std::max(slope, 1e-12));
  }
  previous_stamp_ = ns;
  previous_force_ = force;
  if (out.support_count == 0) {
    return out;
  }
  out.velocity[0] = weighted_mean(out.candidate, unit);
  out.velocity[1] = weighted_mean(out.candidate, force_weight);
  out.velocity[2] = huber(out.candidate, unit, settings_.huber_delta, huber_unit);
  out.velocity[3] = huber(out.candidate, out.confidence, settings_.huber_delta, out.final_weight);
  const auto total = std::accumulate(out.final_weight.begin(), out.final_weight.end(), 0.);
  for (double &weight : out.final_weight) {
    weight /= total;
  }
  if (out.support_count >= 2) {
    double squared = 0.;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (out.support[i]) {
        squared += (out.candidate[i] - out.velocity[0]).squaredNorm();
      }
    }
    out.multileg_rms = std::sqrt(squared / static_cast<double>(out.support_count));
  }
  // Week 7 D_v: weighted per-axis RMS of the candidates around K3, averaged over axes.
  double weight_sum = 0.;
  for (size_t i = 0; i < kLegCount; ++i) {
    if (out.support[i]) weight_sum += out.confidence[i];
  }
  Eigen::Vector3d variance = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < kLegCount; ++i) {
    if (out.support[i] && out.confidence[i] > 0.) {
      const Eigen::Vector3d dev = out.candidate[i] - out.velocity[3];
      variance += (out.confidence[i] * dev.cwiseProduct(dev));
    }
  }
  if (weight_sum > 0.) {
    variance /= weight_sum;
    const Eigen::Vector3d rms = variance.cwiseMax(0.0).cwiseSqrt();
    out.disagreement = (rms.x() + rms.y() + rms.z()) / 3.0;
  } else {
    out.disagreement = 0.;
  }
  return out;
}

Eigen::Matrix3d Estimator::propagated_covariance(const Observation &obs, const Joints &q,
    const Joints &dq, const Eigen::Vector3d &omega, const Eigen::Matrix3d &bias_jacobian,
    const Eigen::Isometry3d &base_from_output, double gyro_sigma) const {
  constexpr double sigma_q = .00038, sigma_dq = .02, step = 1e-5;
  Eigen::Matrix3d joint = Eigen::Matrix3d::Zero(), common_gyro = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < kLegCount; ++i) {
    const double alpha = obs.final_weight[i];
    if (!obs.support[i] || alpha <= 0.) continue;
    const auto joint_velocity = dq.segment<3>(3 * i);
    Eigen::Matrix3d q_jacobian;
    for (int axis = 0; axis < 3; ++axis) {
      Joints plus = q, minus = q;
      plus(3*i+axis) += step;
      minus(3*i+axis) -= step;
      const auto p = model_.foot(i, plus), m = model_.foot(i, minus);
      q_jacobian.col(axis) =
          (-(p.jacobian-m.jacobian)*joint_velocity - omega.cross(p.position-m.position))/(2.*step);
    }
    const auto dq_jacobian = model_.foot(i, q).jacobian;
    joint.noalias() += alpha*alpha*(sigma_q*sigma_q*q_jacobian*q_jacobian.transpose() +
                                    sigma_dq*sigma_dq*dq_jacobian*dq_jacobian.transpose());
    common_gyro += alpha*skew(obs.foot_position[i]);
  }
  // The same body gyro drives both the weighted leg estimate and the lever arm.
  // Combine their Jacobians before propagation to retain the cross terms.
  const Eigen::Matrix3d gyro_jacobian =
      bias_jacobian*common_gyro - skew(base_from_output.translation());
  const Eigen::Matrix3d body = bias_jacobian*joint*bias_jacobian.transpose() +
      gyro_sigma*gyro_sigma*gyro_jacobian*gyro_jacobian.transpose();
  const Eigen::Matrix3d output =
      base_from_output.linear().transpose()*body*base_from_output.linear();
  return .5*(output+output.transpose());
}

Eigen::Vector3d velocity_at_imu(const Eigen::Vector3d &v, const Eigen::Vector3d &omega,
                               const Eigen::Isometry3d &base_from_imu) {
  return base_from_imu.linear().transpose() * (v + omega.cross(base_from_imu.translation()));
}

SegmentIntegrator::SegmentIntegrator(double max_gap) {
  if (!(max_gap > 0. && max_gap <= 60.)) {
    throw std::invalid_argument("integration gap must be between 0 and 60 seconds");
  }
  max_gap_ = static_cast<int64_t>(std::llround(max_gap * 1e9));
}

std::optional<OdometryState> SegmentIntegrator::step(
    int64_t ns, const Eigen::Vector3d &velocity, const Eigen::Quaterniond &attitude) {
  if (!velocity.allFinite() || !attitude.coeffs().allFinite() || attitude.norm() < 1e-6) {
    invalidate();
    return std::nullopt;
  }
  const Eigen::Quaterniond orientation = attitude.normalized();
  const Eigen::Vector3d world_velocity = orientation * velocity;
  if (!ns_ || ns <= *ns_ || ns - *ns_ > max_gap_) {
    ++segment_;
    position_.setZero();
  } else {
    position_ += .5 * (world_velocity + previous_velocity_) * ((ns - *ns_) * 1e-9);
  }
  ns_ = ns;
  previous_velocity_ = world_velocity;
  return OdometryState{position_, orientation, segment_};
}

void SegmentIntegrator::invalidate() {
  ns_.reset();
}

}  // namespace go2_leg_odometry
