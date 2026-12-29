#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <urdf/model.h>

namespace {

using sensor_msgs::msg::JointState;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using Pose = Eigen::Isometry3f;

constexpr size_t kMaxPendingScans = 8;
constexpr int64_t kJointHistoryNs = 3000000000;
constexpr int64_t kNsPerSecond = 1000000000;

int64_t nanoseconds(double seconds)
{
  return std::llround(seconds * kNsPerSecond);
}

Pose fromUrdf(const urdf::Pose & origin)
{
  Pose transform = Pose::Identity();
  transform.linear() = Eigen::Quaternionf(
    origin.rotation.w, origin.rotation.x, origin.rotation.y, origin.rotation.z).toRotationMatrix();
  transform.translation() = Eigen::Vector3f(origin.position.x, origin.position.y, origin.position.z);
  return transform;
}

struct Link
{
  size_t parent;
  Pose parent_from_joint;
  int joint_index = -1;
  Eigen::Vector3f axis = Eigen::Vector3f::Zero();
};

enum class Shape { Box, Cylinder, Sphere };

struct Collision
{
  size_t link_index;
  Pose link_from_shape;
  Shape shape;
  // Box half extents, or [radius, half length, 0] for round shapes.
  Eigen::Vector3f size;

  bool contains(const Eigen::Vector3f & point) const
  {
    switch (shape) {
      case Shape::Box:
        return (point.cwiseAbs().array() <= size.array()).all();
      case Shape::Cylinder:
        return std::abs(point.z()) <= size.y() && point.head<2>().squaredNorm() <= size.x() * size.x();
      case Shape::Sphere:
        return point.squaredNorm() <= size.x() * size.x();
    }
    return false;
  }

  Eigen::Vector3f halfExtentsInBase(const Eigen::Matrix3f & rotation) const
  {
    switch (shape) {
      case Shape::Box:
        return rotation.cwiseAbs() * size;
      case Shape::Cylinder: {
        const Eigen::Array3f axis = rotation.col(2).array().abs();
        return (axis * size.y() + (1.0f - axis.square()).max(0.0f).sqrt() * size.x()).matrix();
      }
      case Shape::Sphere:
        return Eigen::Vector3f::Constant(size.x());
    }
    throw std::logic_error("Unsupported collision shape");
  }
};

struct FilterGeometry
{
  Eigen::AlignedBox3f bounds_in_base;
  std::vector<Pose> shape_from_lidar;
};

struct CloudLayout
{
  std::array<uint32_t, 3> xyz;
  uint32_t time;

  static std::optional<CloudLayout> read(const PointCloud2 & cloud)
  {
    if (cloud.is_bigendian || cloud.width == 0 || cloud.height == 0 ||
        size_t{cloud.width} * cloud.point_step > cloud.row_step ||
        size_t{cloud.row_step} * cloud.height > cloud.data.size()) {
      return std::nullopt;
    }
    const auto offset = [&cloud](const char * name) -> std::optional<uint32_t> {
        const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
          [name](const PointField & candidate) {return candidate.name == name;});
        if (field == cloud.fields.end() || field->datatype != PointField::FLOAT32 ||
            field->count != 1 || size_t{field->offset} + sizeof(float) > cloud.point_step) {
          return std::nullopt;
        }
        return field->offset;
      };
    const auto x = offset("x"), y = offset("y"), z = offset("z"), time = offset("time");
    if (!x || !y || !z || !time) {
      return std::nullopt;
    }
    return CloudLayout{{*x, *y, *z}, *time};
  }
};

float readFloat(const uint8_t * data)
{
  float value;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

struct JointSample
{
  int64_t stamp;
  std::vector<float> positions;
};

struct Scan
{
  PointCloud2::UniquePtr cloud;
  CloudLayout layout;
  int64_t start;
  int64_t duration;
};

class SelfFilter : public rclcpp::Node
{
public:
  SelfFilter()
  : Node("self_filter"),
    lidar_frame_(declare_parameter<std::string>("lidar_frame", "utlidar_lidar"))
  {
    const auto urdf_xml = declare_parameter<std::string>("robot_description", "");
    const auto position = declare_parameter<std::vector<double>>("base_from_lidar_xyz");
    const auto rotation = declare_parameter<std::vector<double>>("base_from_lidar_rotation");
    if (position.size() != 3 || rotation.size() != 9) {
      throw std::invalid_argument("Expected a 3-value translation and a 9-value base-from-lidar rotation");
    }
    const Eigen::Map<const Eigen::Vector3d> xyz(position.data());
    using RowMajorRotation = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    const Eigen::Map<const RowMajorRotation> matrix(rotation.data());
    base_from_lidar_.translation() = xyz.cast<float>();
    base_from_lidar_.linear() = matrix.cast<float>();
    lidar_from_base_ = base_from_lidar_.inverse();

    const double padding = declare_parameter<double>("padding_m", 0.02);
    const double base_padding = declare_parameter<double>("base_padding_m", 0.05);
    if (!std::isfinite(padding) || !std::isfinite(base_padding) || padding < 0 || base_padding < 0) {
      throw std::invalid_argument("Collision padding must be finite and nonnegative");
    }
    envelope_enabled_ = declare_parameter<bool>("envelope_enabled", true);
    const auto envelope_padding = declare_parameter<std::vector<double>>(
      "envelope_padding_xyz_m", {0.04, 0.04, 0.02});
    if (envelope_padding.size() != 3 || !std::all_of(
        envelope_padding.begin(), envelope_padding.end(),
        [](double value) {return std::isfinite(value) && value >= 0.0;})) {
      throw std::invalid_argument("envelope_padding_xyz_m requires three nonnegative finite values");
    }
    envelope_padding_ = Eigen::Map<const Eigen::Vector3d>(envelope_padding.data()).cast<float>();
    sample_period_ = durationParameter("joint_sample_period_s", 0.005);
    max_joint_gap_ = durationParameter("max_joint_gap_s", 0.08);
    max_duration_ = durationParameter("max_scan_duration_s", 0.133333333);

    urdf::Model model;
    if (!model.initString(urdf_xml) || !model.getRoot() || model.getRoot()->name != "base") {
      throw std::invalid_argument("The self-filter needs a Go2 URDF rooted at base");
    }
    addLink(*model.getRoot(), 0, padding, base_padding);
    if (collisions_.empty()) {
      throw std::invalid_argument("The Go2 URDF has no collision geometry");
    }

    const auto input_topic = declare_parameter<std::string>("input_cloud", "/utlidar/cloud");
    const auto joint_topic = declare_parameter<std::string>("joint_states_topic", "joint_states");
    publisher_ = create_publisher<PointCloud2>("cloud_self_filtered", rclcpp::SensorDataQoS());
    cloud_sub_ = create_subscription<PointCloud2>(input_topic, rclcpp::SensorDataQoS(),
        [this](PointCloud2::UniquePtr cloud) {onCloud(std::move(cloud));});
    joint_sub_ = create_subscription<JointState>(joint_topic, rclcpp::QoS(150),
        [this](JointState::ConstSharedPtr state) {onJoints(*state);});
    RCLCPP_INFO(get_logger(), "Filtering %s using %s (%zu collision shapes, %zu joints)",
      input_topic.c_str(), envelope_enabled_ ? "whole-body envelope" : "individual collision shapes",
      collisions_.size(), joint_names_.size());
  }

private:
  int64_t durationParameter(const char * name, double default_value)
  {
    const double seconds = declare_parameter<double>(name, default_value);
    if (!std::isfinite(seconds) || seconds < 0.001 || seconds > 2.0) {
      throw std::invalid_argument(std::string(name) + " must be between 1 ms and 2 s");
    }
    return nanoseconds(seconds);
  }

  void addLink(const urdf::Link & urdf_link, size_t parent, float padding, float base_padding)
  {
    Link link{parent, Pose::Identity()};
    if (const auto & joint = urdf_link.parent_joint) {
      link.parent_from_joint = fromUrdf(joint->parent_to_joint_origin_transform);
      if (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS) {
        link.joint_index = joint_names_.size();
        link.axis = Eigen::Vector3f(joint->axis.x, joint->axis.y, joint->axis.z).normalized();
        joint_names_.push_back(joint->name);
      } else if (joint->type != urdf::Joint::FIXED) {
        throw std::invalid_argument("Unsupported joint type for " + joint->name);
      }
    }
    const size_t index = links_.size();
    links_.push_back(link);

    const float margin = index == 0 ? base_padding : padding;
    for (const auto & collision : urdf_link.collision_array) {
      const auto pose = fromUrdf(collision->origin);
      const auto & geometry = *collision->geometry;
      switch (geometry.type) {
        case urdf::Geometry::BOX: {
          const auto & box = static_cast<const urdf::Box &>(geometry);
          const Eigen::Vector3f half(box.dim.x / 2, box.dim.y / 2, box.dim.z / 2);
          collisions_.push_back({index, pose, Shape::Box, half.array() + margin});
          break;
        }
        case urdf::Geometry::CYLINDER: {
          const auto & cylinder = static_cast<const urdf::Cylinder &>(geometry);
          const Eigen::Vector3f size(cylinder.radius + margin, cylinder.length / 2 + margin, 0);
          collisions_.push_back({index, pose, Shape::Cylinder, size});
          break;
        }
        case urdf::Geometry::SPHERE: {
          const auto & sphere = static_cast<const urdf::Sphere &>(geometry);
          const Eigen::Vector3f size(sphere.radius + margin, 0, 0);
          collisions_.push_back({index, pose, Shape::Sphere, size});
          break;
        }
        default:
          throw std::invalid_argument("Unsupported collision geometry on link " + urdf_link.name);
      }
    }
    for (const auto & child : urdf_link.child_links) {
      addLink(*child, index, padding, base_padding);
    }
  }

  void onJoints(const JointState & message)
  {
    JointSample sample{rclcpp::Time(message.header.stamp).nanoseconds(), {}};
    if (!joints_.empty() && sample.stamp <= joints_.back().stamp) {
      return;
    }
    for (const auto & name : joint_names_) {
      const auto match = std::find(message.name.begin(), message.name.end(), name);
      const size_t index = std::distance(message.name.begin(), match);
      if (match == message.name.end() || index >= message.position.size() ||
          !std::isfinite(message.position[index])) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Missing joint position: %s", name.c_str());
        return;
      }
      sample.positions.push_back(message.position[index]);
    }
    joints_.push_back(std::move(sample));
    while (joints_.front().stamp < joints_.back().stamp - kJointHistoryNs) {
      joints_.pop_front();
    }
    filterReadyScans();
  }

  void onCloud(PointCloud2::UniquePtr cloud)
  {
    if (cloud->header.frame_id != lidar_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Expected cloud frame %s, received %s",
        lidar_frame_.c_str(), cloud->header.frame_id.c_str());
      return;
    }
    const auto layout = CloudLayout::read(*cloud);
    if (!layout) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid PointCloud2 layout. Expected float x/y/z/time");
      return;
    }
    int64_t duration = 0;
    for (size_t row = 0; row < cloud->height; ++row) {
      for (size_t column = 0; column < cloud->width; ++column) {
        const auto * point = cloud->data.data() + row * cloud->row_step + column * cloud->point_step;
        const double time = readFloat(point + layout->time);
        if (std::isfinite(time) && time >= 0 && time <= double(max_duration_) / kNsPerSecond) {
          duration = std::max(duration, nanoseconds(time));
        }
      }
    }
    if (duration == 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No usable relative point times in cloud");
      return;
    }
    if (scans_.size() == kMaxPendingScans) {
      scans_.pop_front();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for synchronized joint states; dropping old cloud");
    }
    const auto start = rclcpp::Time(cloud->header.stamp).nanoseconds();
    scans_.push_back({std::move(cloud), *layout, start, duration});
    filterReadyScans();
  }

  bool interpolateJoints(int64_t stamp, std::vector<float> & positions) const
  {
    const auto upper = std::lower_bound(joints_.begin(), joints_.end(), stamp,
      [](const JointSample & sample, int64_t time) {return sample.stamp < time;});
    if (upper == joints_.end()) {
      return false;
    }
    if (upper->stamp == stamp) {
      positions = upper->positions;
      return true;
    }
    if (upper == joints_.begin()) {
      return false;
    }
    const auto & lower = *std::prev(upper);
    const int64_t gap = upper->stamp - lower.stamp;
    if (gap > max_joint_gap_) {
      return false;
    }
    const float weight = static_cast<float>(stamp - lower.stamp) / gap;
    for (size_t i = 0; i < positions.size(); ++i) {
      positions[i] = lower.positions[i] + weight * (upper->positions[i] - lower.positions[i]);
    }
    return true;
  }

  void prepareGeometry(const std::vector<float> & positions, FilterGeometry & geometry) const
  {
    std::vector<Pose> base_from_link(links_.size());
    base_from_link.front() = Pose::Identity();
    for (size_t i = 1; i < links_.size(); ++i) {
      const auto & link = links_[i];
      base_from_link[i] = base_from_link[link.parent] * link.parent_from_joint;
      if (link.joint_index >= 0) {
        base_from_link[i].rotate(Eigen::AngleAxisf(positions[link.joint_index], link.axis));
      }
    }

    if (!envelope_enabled_) {
      geometry.shape_from_lidar.reserve(collisions_.size());
      for (const auto & collision : collisions_) {
        const Pose base_from_shape = base_from_link[collision.link_index] * collision.link_from_shape;
        geometry.shape_from_lidar.push_back((lidar_from_base_ * base_from_shape).inverse());
      }
      return;
    }

    for (const auto & collision : collisions_) {
      const Pose base_from_shape = base_from_link[collision.link_index] * collision.link_from_shape;
      const Eigen::Vector3f extent = collision.halfExtentsInBase(base_from_shape.linear());
      geometry.bounds_in_base.extend(base_from_shape.translation() - extent);
      geometry.bounds_in_base.extend(base_from_shape.translation() + extent);
    }
    geometry.bounds_in_base.min() -= envelope_padding_;
    geometry.bounds_in_base.max() += envelope_padding_;
  }

  bool isBodyPoint(const FilterGeometry & geometry, const Eigen::Vector3f & lidar_point) const
  {
    if (envelope_enabled_) {
      return geometry.bounds_in_base.contains(base_from_lidar_ * lidar_point);
    }
    for (size_t i = 0; i < collisions_.size(); ++i) {
      if (collisions_[i].contains(geometry.shape_from_lidar[i] * lidar_point)) {
        return true;
      }
    }
    return false;
  }

  size_t sampleIndex(int64_t offset) const
  {
    return (offset + sample_period_ / 2) / sample_period_;
  }

  void filterReadyScans()
  {
    while (!scans_.empty() && !joints_.empty()) {
      auto & scan = scans_.front();
      if (joints_.back().stamp < scan.start + scan.duration) {
        return;
      }
      if (joints_.front().stamp > scan.start || !filter(scan)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Dropping a cloud without joint coverage at its acquisition times");
      }
      scans_.pop_front();
    }
  }

  bool filter(Scan & scan)
  {
    std::vector<FilterGeometry> geometries(sampleIndex(scan.duration) + 1);
    std::vector<float> positions(joint_names_.size());
    for (size_t bin = 0; bin < geometries.size(); ++bin) {
      const int64_t bin_time = std::min(static_cast<int64_t>(bin) * sample_period_, scan.duration);
      if (!interpolateJoints(scan.start + bin_time, positions)) {
        return false;
      }
      prepareGeometry(positions, geometries[bin]);
    }

    auto & cloud = *scan.cloud;
    const float invalid = std::numeric_limits<float>::quiet_NaN();
    size_t removed = 0;
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t column = 0; column < cloud.width; ++column) {
        auto * point = cloud.data.data() + row * cloud.row_step + column * cloud.point_step;
        const Eigen::Vector3f xyz(readFloat(point + scan.layout.xyz[0]),
          readFloat(point + scan.layout.xyz[1]), readFloat(point + scan.layout.xyz[2]));
        const double time = readFloat(point + scan.layout.time);
        if (!xyz.allFinite() || !std::isfinite(time) ||
            time < 0 || time > double(max_duration_) / kNsPerSecond) {
          continue;
        }
        if (isBodyPoint(geometries[sampleIndex(nanoseconds(time))], xyz)) {
          // Preserve point time, including the last sample used for scan timing.
          for (const auto offset : scan.layout.xyz) {
            std::memcpy(point + offset, &invalid, sizeof(invalid));
          }
          ++removed;
        }
      }
    }
    cloud.is_dense = cloud.is_dense && removed == 0;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Masked %zu of %zu points in the latest scan",
      removed, size_t{cloud.width} * cloud.height);
    publisher_->publish(std::move(scan.cloud));
    return true;
  }

  const std::string lidar_frame_;
  Pose base_from_lidar_ = Pose::Identity();
  Pose lidar_from_base_ = Pose::Identity();
  bool envelope_enabled_;
  Eigen::Vector3f envelope_padding_;
  int64_t sample_period_, max_joint_gap_, max_duration_;
  std::vector<Link> links_;
  std::vector<Collision> collisions_;
  std::vector<std::string> joint_names_;
  std::deque<JointSample> joints_;
  std::deque<Scan> scans_;
  rclcpp::Publisher<PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<JointState>::SharedPtr joint_sub_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SelfFilter>());
  rclcpp::shutdown();
  return 0;
}
