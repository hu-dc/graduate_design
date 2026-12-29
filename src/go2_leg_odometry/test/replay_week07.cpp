// Offline replay of the Week 7 dataset through the V0.2 observation chain.
//
// Reads one CSV with the raw node inputs (t, q[12], dq[12], gyro[3], force[4])
// and writes the observation chain output (K3 velocity, K4 decision, bias,
// R3 covariance) so that the Python reference can be compared frame by frame.
//
// Usage: replay_week07 <urdf> <input.csv> <output.csv> [--bias] [--k4]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "go2_leg_odometry/contact_state.hpp"
#include "go2_leg_odometry/estimator.hpp"
#include "go2_leg_odometry/single_support_gate.hpp"
#include "go2_leg_odometry/velocity_bias.hpp"
#include "go2_leg_odometry/velocity_covariance.hpp"

using namespace go2_leg_odometry;

namespace {

std::vector<double> split(const std::string &line) {
  std::vector<double> out;
  const char *p = line.c_str();
  char *end = nullptr;
  while (*p != '\0') {
    const double v = std::strtod(p, &end);
    if (end == p) break;
    out.push_back(v);
    p = end;
    if (*p == ',') ++p;
  }
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 4) {
    std::cerr << "usage: " << argv[0] << " <urdf> <input.csv> <output.csv> [--bias] [--k4]\n";
    return 2;
  }
  bool use_bias = false;
  bool use_k4 = false;
  bool legacy = false;
  K4Settings k4_settings;
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--bias") use_bias = true;
    if (arg == "--k4") use_k4 = true;
    if (arg == "--legacy") legacy = true;
    if (arg == "--age") k4_settings.age_min = std::atof(argv[++i]);
    if (arg == "--jump") k4_settings.speed_jump = std::atof(argv[++i]);
    if (arg == "--stale") k4_settings.stale_window = std::atof(argv[++i]);
  }

  Go2Kinematics model = Go2Kinematics::from_file(argv[1], "base");
  Settings settings;
  settings.restart_on_chatter = legacy;  // V0.1: restart the age on every dropout
  Estimator estimator(model, settings);
  SingleSupportGate gate(k4_settings);
  BiasModel bias = BiasModel::week6();
  bias.validate();
  R3Params r3;
  r3.validate();

  std::ifstream in(argv[2]);
  if (!in) {
    std::cerr << "cannot open " << argv[2] << "\n";
    return 1;
  }
  std::ofstream out(argv[3]);
  if (!out) {
    std::cerr << "cannot write " << argv[3] << "\n";
    return 1;
  }
  out << "t,vx,vy,vz,sigma,valid,reason,support_count,n_eff,single,single_age,"
         "reference_age,jump,disagreement,impact_kn,k3x,k3y,k3z\n";
  out.setf(std::ios::fixed);
  out.precision(9);

  std::string line;
  size_t rows = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    const std::vector<double> v = split(line);
    if (v.size() < 32) continue;
    const double t = v[0];
    Joints q, dq;
    for (int i = 0; i < 12; ++i) {
      q(i) = v[1 + i];
      dq(i) = v[13 + i];
    }
    const Eigen::Vector3d gyro(v[25], v[26], v[27]);
    std::array<double, 4> force{v[28], v[29], v[30], v[31]};
    const int64_t ns = static_cast<int64_t>(std::llround(t * 1e9));

    const Observation obs = estimator.step(ns, q, dq, gyro, force);
    const Eigen::Vector3d k3 = obs.velocity[3];
    const bool finite = k3.allFinite();
    K4Decision decision = gate.update(t, k3, finite, obs.support, obs.state, obs.contact_age);
    if (!use_k4) {
      decision.valid = finite;
      decision.reason = finite ? RejectReason::kAccepted : RejectReason::kNotFinite;
    }

    double w_sum = 0.;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (obs.support[i]) w_sum += obs.confidence[i];
    }
    double n_eff = 0.;
    if (w_sum > 0.) {
      double sq = 0.;
      for (size_t i = 0; i < kLegCount; ++i) {
        if (obs.support[i]) sq += obs.confidence[i] * obs.confidence[i];
      }
      n_eff = w_sum * w_sum / std::max(sq, 1e-12);
    }
    double impact = 0.;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (obs.support[i]) impact = std::max(impact, std::abs(obs.force_rate[i]));
    }
    impact /= 1000.;

    Eigen::Vector3d value = k3;
    if (decision.valid && use_bias) value = bias.apply(k3);
    const double variance = r3_variance(r3, obs.disagreement, impact, decision.single);
    const double sigma = std::sqrt(variance);

    out << t << ',' << value.x() << ',' << value.y() << ',' << value.z() << ',' << sigma
        << ',' << (decision.valid ? 1 : 0) << ',' << static_cast<int>(decision.reason) << ','
        << decision.support_count << ',' << n_eff << ',' << (decision.single ? 1 : 0) << ','
        << decision.single_age << ',' << (std::isfinite(decision.reference_age) ? decision.reference_age : -1.)
        << ',' << (std::isfinite(decision.jump) ? decision.jump : -1.) << ','
        << (std::isfinite(obs.disagreement) ? obs.disagreement : -1.) << ',' << impact << ','
        << k3.x() << ',' << k3.y() << ',' << k3.z() << '\n';
    ++rows;
  }
  std::cerr << "replayed " << rows << " rows\n";
  return rows > 0 ? 0 : 1;
}
