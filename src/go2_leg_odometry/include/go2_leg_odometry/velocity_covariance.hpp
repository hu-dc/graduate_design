#pragma once

#include <Eigen/Core>

namespace go2_leg_odometry {

// R3: adaptive foot-velocity observation covariance (Week 7 Day 6).
//
//   var(t) = s_prop^2 + k_base + k_dv * D_v + k_impact * S_t + k_single * [N_s == 1]
//
// D_v  weighted multi-leg disagreement (m/s), S_t impact severity (kN/s = |dF/dt|/1000),
// [N_s == 1] the single-support indicator.  C_t is constant on accepted frames,
// so a (1 - C_t) term is unidentifiable after the K4 gate and was dropped in
// the Week 7 fit.  Coefficients come from `week07/data/day6_adaptive.json`.
struct R3Params {
  double s_prop = 0.0045;                  // propagated sensor error (m/s)
  double k_base = 1e-7;                    // residual model error (m^2/s^2)
  double k_disagreement = 6.376715746292897e-04;
  double k_impact = 1e-9;
  double k_single = 4.057094450506707e-05;
  double var_min = 1e-8;                   // sigma_min = 1e-4 m/s
  double var_max = 0.25;                   // sigma_max = 0.5 m/s

  void validate() const;
};

double r3_variance(const R3Params &params, double disagreement, double impact_kn, bool single);

/// Positive additive contact variance after velocity bias compensation.
double contact_variance(const Eigen::Vector4d &coefficients, double disagreement,
                        double impact_kn, bool single);

// Covariance models that are frozen for the regression baseline.
struct FixedCovariance {
  static constexpr double kR0Sigma = 0.0062717825588455975;  // Week 7 R0
  static Eigen::Matrix3d isotropic(double sigma);
  static Eigen::Matrix3d r1();  // Week 7 R1, anisotropic and fixed
};

}  // namespace go2_leg_odometry
