#pragma once

#include <Eigen/Core>

namespace go2_leg_odometry {

// Week 6 K3-B1 systematic-bias compensation, frozen as the validated baseline.
//
//   v_corrected = (v_k3 - bias) / scale
//
// The model is affine and per axis; the coefficients are the Week 6 fits
// stored in `go2_slam_research/week06/data/day5_compensation.json`.  For a live
// robot the same numbers must be re-estimated from that robot's own data: the
// model was fitted in simulation and is only a nominal prior.
struct BiasModel {
  Eigen::Vector3d scale = Eigen::Vector3d(0.9180074388448257, 0.9369026323528555, 0.9977874194263519);
  Eigen::Vector3d bias = Eigen::Vector3d(0.0009268840717888955, -3.604674123067564e-05,
                                         -0.00028482988802936907);

  void validate() const;
  Eigen::Vector3d apply(const Eigen::Vector3d &velocity) const;
  static BiasModel week6();
};

}  // namespace go2_leg_odometry
