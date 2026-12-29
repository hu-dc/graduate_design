#include "go2_leg_odometry/estimator.hpp"

#include <stdexcept>

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace go2_leg_odometry;

using JointRows = Eigen::Matrix<double, Eigen::Dynamic, kJointCount, Eigen::RowMajor>;
using VecRows = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using ForceRows = Eigen::Matrix<double, Eigen::Dynamic, kLegCount, Eigen::RowMajor>;
using Times = Eigen::Matrix<int64_t, Eigen::Dynamic, 1>;

PYBIND11_MODULE(go2_leg_research, module) {
  py::class_<Go2Kinematics>(module, "Go2Kinematics")
    .def_static("from_file", &Go2Kinematics::from_file,
                py::arg("path"), py::arg("base_frame") = "base")
    .def_static("joint_names", &Go2Kinematics::joint_names)
    .def("forward", [](const Go2Kinematics &model, size_t leg, const Joints &q) {
      return model.foot(leg, q).position;
    })
    .def("jacobian", [](const Go2Kinematics &model, size_t leg, const Joints &q) {
      return model.foot(leg, q).jacobian;
    })
    .def("foot_velocity", [](const Go2Kinematics &model, size_t leg, const Joints &q, const Joints &dq) {
      return Eigen::Vector3d(model.foot(leg, q).jacobian * dq.segment<3>(3 * leg));
    })
    .def("all_foot_positions", &Go2Kinematics::all_foot_positions)
    .def("evaluate", [](const Go2Kinematics &model, const JointRows &q, const JointRows &dq) {
      if (q.rows() != dq.rows()) {
        throw std::invalid_argument("q and dq must have the same number of rows");
      }
      JointRows p(q.rows(), kJointCount), v(q.rows(), kJointCount);
      Eigen::Matrix<double, Eigen::Dynamic, 36, Eigen::RowMajor> J(q.rows(), 36);
      for (Eigen::Index row = 0; row < q.rows(); ++row) {
        for (size_t i = 0; i < kLegCount; ++i) {
          const auto foot = model.foot(i, q.row(row).transpose());
          p.block<1, 3>(row, 3 * i) = foot.position.transpose();
          v.block<1, 3>(row, 3 * i) = (foot.jacobian * dq.block<1, 3>(row, 3 * i).transpose()).transpose();
          for (int j = 0; j < 3; ++j) {
            J.block<1, 3>(row, 9 * i + 3 * j) = foot.jacobian.row(j);
          }
        }
      }
      return py::make_tuple(p, v, J);
    })
    .def("observe", [](const Go2Kinematics &model, const Times &ns, const JointRows &q,
                      const JointRows &dq, const VecRows &gyro, const ForceRows &force) {
      if (ns.size() != q.rows() || ns.size() != dq.rows() || ns.size() != gyro.rows() ||
          ns.size() != force.rows()) {
        throw std::invalid_argument("observation input lengths differ");
      }
      Estimator estimator(model);
      JointRows methods(ns.size(), kJointCount), legs(ns.size(), kJointCount);
      ForceRows confidence(ns.size(), kLegCount), support(ns.size(), kLegCount);
      for (Eigen::Index row = 0; row < ns.size(); ++row) {
        std::array<double, kLegCount> f;
        for (size_t i = 0; i < kLegCount; ++i) {
          f[i] = force(row, i);
        }
        const auto state = estimator.step(ns[row], q.row(row).transpose(), dq.row(row).transpose(),
                                         gyro.row(row).transpose(), f);
        for (size_t i = 0; i < kLegCount; ++i) {
          methods.block<1, 3>(row, 3*i) = state.velocity[i].transpose();
          legs.block<1, 3>(row, 3*i) = state.candidate[i].transpose();
          confidence(row, i) = state.confidence[i];
          support(row, i) = state.support[i];
        }
      }
      return py::make_tuple(methods, legs, confidence, support);
    });
  module.def("integrate", [](const Times &ns, const VecRows &velocity,
                              const ForceRows &attitude_xyzw, double max_gap) {
    if (ns.size() != velocity.rows() || ns.size() != attitude_xyzw.rows()) {
      throw std::invalid_argument("integration input lengths differ");
    }
    SegmentIntegrator integrator(max_gap);
    VecRows position = VecRows::Constant(ns.size(), 3, std::numeric_limits<double>::quiet_NaN());
    Times segments = Times::Zero(ns.size());
    for (Eigen::Index i = 0; i < ns.size(); ++i) {
      Eigen::Quaterniond q(attitude_xyzw(i, 3), attitude_xyzw(i, 0),
                           attitude_xyzw(i, 1), attitude_xyzw(i, 2));
      const auto output = integrator.step(ns[i], velocity.row(i).transpose(), q);
      if (output) {
        position.row(i) = output->position.transpose();
        segments[i] = output->segment;
      }
    }
    return py::make_tuple(position, segments);
  });
  module.def("velocity_at_imu", [](const Eigen::Vector3d &v, const Eigen::Vector3d &w,
                                  const Eigen::Matrix3d &r, const Eigen::Vector3d &p) {
    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    tf.linear() = r;
    tf.translation() = p;
    return velocity_at_imu(v, w, tf);
  });
}
