#pragma once

#include <array>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <urdf_model/model.h>

namespace go2_leg_odometry {

inline constexpr size_t kLegCount = 4;
inline constexpr size_t kJointCount = 12;
inline constexpr std::array<const char *, kLegCount> kLegNames{"FR", "FL", "RR", "RL"};
using Joints = Eigen::Matrix<double, kJointCount, 1>;
using FootVectors = std::array<Eigen::Vector3d, kLegCount>;

struct FootKinematics {
  Eigen::Vector3d position;
  Eigen::Matrix3d jacobian;
};

class Go2Kinematics {
public:
  explicit Go2Kinematics(const urdf::ModelInterface &model,
                         const std::string &base_frame = "base");
  static Go2Kinematics from_file(const std::string &path, const std::string &base_frame = "base");

  FootKinematics foot(size_t leg, const Joints &q) const;
  FootVectors all_foot_positions(const Joints &q) const;
  FootVectors all_foot_velocities(const Joints &q, const Joints &dq) const;
  static const std::array<std::string, kJointCount> &joint_names();

  // Pose of a rigidly mounted sensor, mapping sensor coordinates to base coordinates.
  static Eigen::Isometry3d fixed_transform(const urdf::ModelInterface &model,
                                           const std::string &base_frame,
                                           const std::string &sensor_frame);

private:
  struct Joint {
    Eigen::Isometry3d origin;
    Eigen::Vector3d axis;
    int local_index;
  };
  std::array<std::vector<Joint>, kLegCount> chains_;
};

}  // namespace go2_leg_odometry
