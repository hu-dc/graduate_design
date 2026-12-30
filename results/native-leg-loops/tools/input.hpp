#include <fstream>
#include <iomanip>
namespace research {
template<typename Value>
bool read_record(std::istream &file, Value &value)
{
    if (file.read(reinterpret_cast<char *>(&value), sizeof(value)))
        return true;
    if (file.eof() && file.gcount() == 0)
        return false;
    throw std::runtime_error("Truncated offline input record");
}

builtin_interfaces::msg::Time stamp(std::int64_t nanoseconds)
{
    return rclcpp::Time(nanoseconds);
}

sensor_msgs::msg::Imu::UniquePtr read_imu(std::istream &file)
{
    std::int64_t ns;
    if (!read_record(file, ns))
        return {};
    std::array<double, 6> values;
    if (!read_record(file, values))
        throw std::runtime_error("Missing IMU measurement");
    auto msg = std::make_unique<sensor_msgs::msg::Imu>();
    msg->header.stamp = stamp(ns);
    msg->angular_velocity.x = values[0];
    msg->angular_velocity.y = values[1];
    msg->angular_velocity.z = values[2];
    msg->linear_acceleration.x = values[3];
    msg->linear_acceleration.y = values[4];
    msg->linear_acceleration.z = values[5];
    return msg;
}

struct InputScan
{
    sensor_msgs::msg::PointCloud2::UniquePtr msg;
    double end_seconds = 0;
};

InputScan read_scan(std::istream &file)
{
    std::int64_t ns;
    if (!read_record(file, ns))
        return {};
    std::int64_t end_ns;
    std::uint32_t count;
    if (!read_record(file, end_ns) || !read_record(file, count) || count == 0 || count > 100000)
        throw std::runtime_error("Invalid offline cloud header");
    auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
    cloud->header.stamp = stamp(ns);
    cloud->header.frame_id = "utlidar_lidar";
    cloud->height = 1;
    cloud->width = count;
    cloud->point_step = 24;
    cloud->row_step = count * cloud->point_step;
    cloud->is_bigendian = false;
    cloud->is_dense = false;
    std::uint32_t offset = 0;
    for (const char *name : {"x", "y", "z", "intensity", "time", "ring"})
    {
        sensor_msgs::msg::PointField field;
        field.name = name;
        field.offset = offset;
        field.count = 1;
        field.datatype = offset == 20 ? sensor_msgs::msg::PointField::UINT16
                                      : sensor_msgs::msg::PointField::FLOAT32;
        offset += 4;
        cloud->fields.push_back(field);
    }
    cloud->data.resize(cloud->row_step);
    if (!file.read(reinterpret_cast<char *>(cloud->data.data()), cloud->data.size()))
        throw std::runtime_error("Truncated offline cloud payload");
    return {std::move(cloud), rclcpp::Time(end_ns).seconds()};
}


}
