// Week 8 day 2 unit tests: observation time base and covariance reference point.
//
// Plain assertions on purpose: the package has no gtest dependency and this
// binary is installed so the same checks run on the robot.

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "go2_leg_odometry/observation_manager.hpp"
#include "go2_leg_odometry/time_alignment.hpp"
#include "go2_leg_odometry/velocity_transform.hpp"

using go2_leg_odometry::ImuVelocityObservation;
using go2_leg_odometry::LegVelocityObservation;
using go2_leg_odometry::ObservationCache;
using go2_leg_odometry::ObservationManager;
using go2_leg_odometry::TimeAlignmentParams;

namespace {

int failures = 0;

void check(bool condition, const std::string &name) {
  std::printf("%s %s\n", condition ? "PASS" : "FAIL", name.c_str());
  if (!condition) {
    ++failures;
  }
}

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

LegVelocityObservation observation(double t, bool valid = true) {
  LegVelocityObservation o;
  o.timestamp = t;
  o.valid = valid;
  o.velocity_imu = Eigen::Vector3d::Zero();
  return o;
}

void test_time_alignment() {
  ObservationCache cache;
  check(cache.push(observation(1.000)), "push first sample");
  check(!cache.push(observation(1.000)), "repeated tick is dropped");
  check(cache.push(observation(1.002)), "push second sample");

  cache.set_match_window(0.001);
  check(!cache.match(1.0035).has_value(), "1 ms window rejects a 1.5 ms offset");
  cache.set_match_window(0.005);
  check(cache.match(1.0035).has_value(), "5 ms window accepts a 1.5 ms offset");
  cache.set_match_window(0.010);
  check(cache.match(1.0105).has_value(), "10 ms window accepts a 8.5 ms offset");

  // No interpolation: a target exactly between two samples must not be matched
  // when neither sample is inside the window.
  cache.set_match_window(0.0005);
  check(!cache.match(1.001).has_value(), "no interpolation between samples");
  cache.set_match_window(0.005);

  // Invalid observations are never served.
  cache.push(observation(1.010, false));
  check(!cache.match(1.010).has_value(), "invalid sample is not served");

  // Staleness: a sample beyond max_age is not matched, even in the window.
  ObservationCache stale;
  stale.push(observation(1.000));
  check(!stale.match(1.060).has_value(), "stale sample beyond max_age is rejected");

  // Device restart: time going backwards clears the cache.
  ObservationCache restart;
  restart.push(observation(10.0));
  restart.push(observation(10.1));
  check(restart.size() == 2, "two samples cached");
  check(restart.push(observation(0.5)), "backwards time is accepted after a reset");
  check(restart.size() == 1, "cache cleared on device restart");
  check(restart.restarts() == 1, "restart counted");
  check(!restart.match(9.9).has_value(), "old samples are not resurrected");

  // Cache eviction.
  ObservationCache evicting;
  evicting.push(observation(1.0));
  evicting.push(observation(3.0));
  check(evicting.size() == 1, "samples older than cache_seconds are evicted");
}

void test_covariance_transform() {
  const Eigen::Isometry3d base_from_imu =
      (Eigen::Translation3d(Eigen::Vector3d(0.02, 0.01, 0.03)) *
       Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ()))
          .inverse();

  // Pure rotation, no translation: only the frame changes.
  {
    const Eigen::Vector3d v(0.3, -0.1, 0.02);
    const Eigen::Matrix3d cov = 1e-4 * Eigen::Matrix3d::Identity();
    const auto result = go2_leg_odometry::transform_to_imu(
        v, cov, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Zero(),
        base_from_imu);
    const Eigen::Vector3d expected = base_from_imu.linear().transpose() * v;
    check((result.velocity_imu - expected).norm() < 1e-12, "rotation-only velocity");
    check(go2_leg_odometry::is_valid_covariance(result.covariance), "rotation-only covariance is PD");
  }

  // Lever arm with a yaw rate: the IMU origin moves faster than the body origin.
  {
    const Eigen::Vector3d v(0.4, 0.0, 0.0);
    const Eigen::Vector3d omega(0.0, 0.0, 1.0);
    const Eigen::Vector3d lever = base_from_imu.translation();
    const Eigen::Matrix3d cov = 1e-4 * Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d cov_omega = 1e-6 * Eigen::Matrix3d::Identity();
    const auto result = go2_leg_odometry::transform_to_imu(
        v, cov, omega, cov_omega, Eigen::Matrix3d::Zero(), base_from_imu);
    const Eigen::Vector3d expected_body = v + omega.cross(lever);
    const Eigen::Vector3d expected = base_from_imu.linear().transpose() * expected_body;
    check((result.velocity_imu - expected).norm() < 1e-12, "lever arm velocity");
    const Eigen::Matrix3d a = -go2_leg_odometry::skew(lever);
    const Eigen::Matrix3d expected_cov =
        base_from_imu.linear().transpose() * (cov + a * cov_omega * a.transpose()) * base_from_imu.linear();
    check((result.covariance - expected_cov).norm() < 1e-15, "lever arm covariance");
  }

  // The full covariance must stay symmetric and positive definite.
  {
    Eigen::Matrix3d cov;
    cov << 3e-5, 2e-6, 0.0, 2e-6, 4e-5, -1e-6, 0.0, -1e-6, 2e-5;
    const Eigen::Matrix3d cross = 1e-7 * Eigen::Matrix3d::Identity();
    const auto result = go2_leg_odometry::transform_to_imu(
        Eigen::Vector3d(0.2, 0.1, 0.0), cov, Eigen::Vector3d(0.1, -0.05, 0.3),
        1e-6 * Eigen::Matrix3d::Identity(), cross, base_from_imu);
    check(go2_leg_odometry::is_valid_covariance(result.covariance), "full covariance stays PD");
    check((result.covariance - result.covariance.transpose()).norm() < 1e-18, "full covariance symmetric");
  }

  // Splitting must not create or destroy variance.
  {
    const Eigen::Matrix3d cov = 6e-5 * Eigen::Matrix3d::Identity();
    const auto split = go2_leg_odometry::split_covariance(cov, 0.0045);
    check(near((split.propagated + split.contact)(0, 0), cov(0, 0)), "covariance split is additive");
    const auto tiny = go2_leg_odometry::split_covariance(1e-9 * Eigen::Matrix3d::Identity(), 0.0045);
    check(tiny.contact.isZero(1e-15), "split does not produce negative contact variance");
  }
}

void test_dropouts() {
  const double gaps[] = {0.04, 0.15, 0.22, 0.50, 2.49, 5.00};
  for (double gap : gaps) {
    ObservationManager::Settings settings;
    settings.max_age = 0.05;
    settings.timeout = 0.25;
    ObservationManager manager(settings);
    double t = 0.0;
    uint64_t sequence = 0;
    for (int i = 0; i < 100; ++i, t += 0.01) {  // 1 s of healthy stream
      auto o = observation(t);
      o.sequence = ++sequence;
      manager.submit(o);
    }
    const double resume = t + gap;
    // Inside the gap there is no measurement: never a stale or zero velocity.
    const auto during = manager.observation(resume - 0.001);
    if (gap > settings.max_age) {
      check(!during.has_value(), "dropout longer than max_age serves nothing");
    } else {
      check(during.has_value(), "dropout shorter than max_age reuses a fresh sample");
    }
    const auto decision = manager.fetch(resume - 0.001);
    check(decision.stale == (gap > settings.timeout), "stale flag follows the timeout");
    // The stream resumes: the next scan gets a fresh, non-zero observation.
    for (int i = 0; i < 3; ++i) {
      auto o = observation(resume + 0.01 * i);
      o.sequence = ++sequence;
      o.velocity_imu = Eigen::Vector3d(0.3, 0.0, 0.0);
      manager.submit(o);
    }
    const auto after = manager.observation(resume + 0.02);
    check(after.has_value(), "stream recovers after the dropout");
    check(after.has_value() && (after->velocity_imu - Eigen::Vector3d(0.3, 0.0, 0.0)).norm() < 1e-12,
          "recovered observation is the new sample, not the old one");
    check(after.has_value() && after->sequence > 100, "recovery does not replay an old sequence");
  }
}

}  // namespace

int main() {
  test_time_alignment();
  test_covariance_transform();
  test_dropouts();
  std::printf("%s (%d failure%s)\n", failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED", failures,
              failures == 1 ? "" : "s");
  return failures == 0 ? 0 : 1;
}
