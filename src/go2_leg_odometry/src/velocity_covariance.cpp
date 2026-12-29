#include "go2_leg_odometry/velocity_covariance.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go2_leg_odometry {

void R3Params::validate() const {
  if (!(s_prop >= 0.0)) throw std::invalid_argument("r3 s_prop must be non-negative");
  if (!(k_base >= 0.0) || !(k_disagreement >= 0.0) || !(k_impact >= 0.0) || !(k_single >= 0.0))
    throw std::invalid_argument("r3 coefficients must be non-negative");
  if (!(var_min > 0.0) || !(var_max > var_min))
    throw std::invalid_argument("r3 variance bounds must satisfy 0 < var_min < var_max");
}

double r3_variance(const R3Params &params, double disagreement, double impact_kn, bool single) {
  const double dv = std::isfinite(disagreement) && disagreement > 0.0 ? disagreement : 0.0;
  const double impact = std::isfinite(impact_kn) && impact_kn > 0.0 ? impact_kn : 0.0;
  double var = params.s_prop * params.s_prop + params.k_base +
               params.k_disagreement * dv + params.k_impact * impact +
               (single ? params.k_single : 0.0);
  return std::clamp(var, params.var_min, params.var_max);
}

double contact_variance(const Eigen::Vector4d &coefficients, double disagreement,
                        double impact_kn, bool single) {
  const double dv = single ? 0. : disagreement;
  if (!coefficients.allFinite() || (coefficients.array() < 0.).any() ||
      !std::isfinite(dv) || dv < 0. || !std::isfinite(impact_kn) || impact_kn < 0.)
    throw std::invalid_argument("Invalid R3 contact feature or coefficient");
  return coefficients.dot(Eigen::Vector4d(1.,dv,impact_kn,single ? 1. : 0.));
}

Eigen::Matrix3d FixedCovariance::isotropic(double sigma) {
  return Eigen::Matrix3d::Identity() * (sigma * sigma);
}

Eigen::Matrix3d FixedCovariance::r1() {
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  cov(0, 0) = 1.0292979836853863e-04;
  cov(1, 1) = 1.1152842198727308e-05;
  cov(2, 2) = 3.923128829053561e-06;
  return cov;
}

}  // namespace go2_leg_odometry
