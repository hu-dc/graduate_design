#include "go2_leg_odometry/velocity_bias.hpp"

#include <cmath>
#include <stdexcept>

namespace go2_leg_odometry {

void BiasModel::validate() const {
  for (int i = 0; i < 3; ++i) {
    if (!(scale(i) > 0.5 && scale(i) < 2.0))
      throw std::invalid_argument("bias scale must be in (0.5, 2.0)");
    if (!(std::abs(bias(i)) < 0.5)) throw std::invalid_argument("bias offset must be < 0.5 m/s");
  }
}

Eigen::Vector3d BiasModel::apply(const Eigen::Vector3d &velocity) const {
  return (velocity - bias).cwiseQuotient(scale);
}

BiasModel BiasModel::week6() { return BiasModel{}; }

}  // namespace go2_leg_odometry
