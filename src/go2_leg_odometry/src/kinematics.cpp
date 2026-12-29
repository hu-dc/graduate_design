#include "go2_leg_odometry/kinematics.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <urdf_parser/urdf_parser.h>

namespace go2_leg_odometry {
namespace {

Eigen::Isometry3d transform(const urdf::Pose &pose) {
  const auto &p = pose.position;
  const auto &r = pose.rotation;
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  return result;
}

std::vector<urdf::JointConstSharedPtr> chain(
    const urdf::ModelInterface &model, const std::string &base, const std::string &target) {
  if (!model.getLink(base)) {
    throw std::invalid_argument("URDF has no base link " + base);
  }
  std::vector<urdf::JointConstSharedPtr> result;
  for (auto link = model.getLink(target); link && link->name != base;) {
    if (!link->parent_joint) {
      throw std::invalid_argument(target + " is not a descendant of " + base);
    }
    result.push_back(link->parent_joint);
    link = model.getLink(link->parent_joint->parent_link_name);
  }
  if (!model.getLink(target)) {
    throw std::invalid_argument("URDF has no target link " + target);
  }
  std::reverse(result.begin(), result.end());
  return result;
}

}  // namespace

const std::array<std::string, kJointCount> &Go2Kinematics::joint_names() {
  static const auto names = [] {
    std::array<std::string, kJointCount> result;
    for (size_t leg = 0; leg < kLegCount; ++leg) {
      size_t i = leg * 3;
      for (const char *suffix : {"_hip_joint", "_thigh_joint", "_calf_joint"}) {
        result[i++] = std::string(kLegNames[leg]) + suffix;
      }
    }
    return result;
  }();
  return names;
}

Go2Kinematics::Go2Kinematics(const urdf::ModelInterface &model, const std::string &base) {
  const auto &names = joint_names();
  for (size_t leg = 0; leg < kLegCount; ++leg) {
    int moving = 0;
    for (const auto &joint : chain(model, base, std::string(kLegNames[leg]) + "_foot")) {
      Joint element{transform(joint->parent_to_joint_origin_transform),
                    Eigen::Vector3d::Zero(), -1};
      if (joint->type != urdf::Joint::FIXED) {
        if ((joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::CONTINUOUS) ||
            moving >= 3 || joint->name != names[3 * leg + moving] || joint->mimic) {
          throw std::invalid_argument("Unexpected moving joint " + joint->name);
        }
        const Eigen::Vector3d axis(joint->axis.x, joint->axis.y, joint->axis.z);
        if (!axis.allFinite() || axis.norm() < 1e-12) {
          throw std::invalid_argument("Invalid axis in " + joint->name);
        }
        element.axis = axis.normalized();
        element.local_index = moving++;
      }
      chains_[leg].push_back(element);
    }
    if (moving != 3) {
      throw std::invalid_argument(std::string(kLegNames[leg]) + " needs three moving joints");
    }
  }
}

Go2Kinematics Go2Kinematics::from_file(const std::string &path, const std::string &base) {
  std::ifstream file(path);
  if (!file) {
    throw std::invalid_argument("Cannot open URDF " + path);
  }
  std::ostringstream xml;
  xml << file.rdbuf();
  const auto model = urdf::parseURDF(xml.str());
  if (!model) {
    throw std::invalid_argument("Cannot parse URDF " + path);
  }
  return Go2Kinematics(*model, base);
}

Eigen::Isometry3d Go2Kinematics::fixed_transform(
    const urdf::ModelInterface &model, const std::string &base, const std::string &target) {
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  for (const auto &joint : chain(model, base, target)) {
    if (joint->type != urdf::Joint::FIXED) {
      throw std::invalid_argument(target + " is not rigidly mounted to " + base);
    }
    result = result * transform(joint->parent_to_joint_origin_transform);
  }
  return result;
}

FootKinematics Go2Kinematics::foot(size_t leg, const Joints &q) const {
  Eigen::Isometry3d current = Eigen::Isometry3d::Identity();
  std::array<Eigen::Vector3d, 3> axes, pivots;
  for (const auto &joint : chains_.at(leg)) {
    current = current * joint.origin;
    const int i = joint.local_index;
    if (i >= 0) {
      axes[i] = current.linear() * joint.axis;
      pivots[i] = current.translation();
      current.rotate(Eigen::AngleAxisd(q[3 * leg + i], joint.axis));
    }
  }
  FootKinematics result;
  result.position = current.translation();
  for (int i = 0; i < 3; ++i) {
    result.jacobian.col(i) = axes[i].cross(result.position - pivots[i]);
  }
  return result;
}

FootVectors Go2Kinematics::all_foot_positions(const Joints &q) const {
  FootVectors out;
  for (size_t i = 0; i < kLegCount; ++i) {
    out[i] = foot(i, q).position;
  }
  return out;
}

FootVectors Go2Kinematics::all_foot_velocities(const Joints &q, const Joints &dq) const {
  FootVectors out;
  for (size_t i = 0; i < kLegCount; ++i) {
    out[i] = foot(i, q).jacobian * dq.segment<3>(3 * i);
  }
  return out;
}

}  // namespace go2_leg_odometry
