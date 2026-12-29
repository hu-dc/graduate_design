#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>

#include <rclcpp/serialization.hpp>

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


class Observations {
public:
    using Message = go2_leg_odometry::msg::LegVelocity;

    void open(const std::filesystem::path &path)
    {
        if (path.empty()) return;
        source_.open(path, std::ios::binary);
        if (!source_) throw std::runtime_error("Unable to open observations");
        advance();
    }

    template <typename Sink>
    void feed(double time, double lookahead, Sink &shadow, double delivery_delay = 0.0)
    {
        while (next_ && rclcpp::Time(next_->header.stamp).seconds() <= time + lookahead - delivery_delay)
        {
            shadow.observe(*next_);
            advance();
        }
    }

    static double arrival(std::int64_t sample, double delay, double jitter, bool reorder)
    {
        std::uint64_t mixed = static_cast<std::uint64_t>(sample) ^ 0x9e3779b97f4a7c15ULL;
        mixed = (mixed ^ (mixed >> 30)) * 0xbf58476d1ce4e5b9ULL;
        mixed = (mixed ^ (mixed >> 27)) * 0x94d049bb133111ebULL;
        const double fraction = static_cast<double>(mixed >> 11) * 0x1p-53;
        const double extra = reorder && mixed % 17 == 0 ? .018 : 0.;
        return sample * 1e-9 + delay + jitter * fraction + extra;
    }

    void rewind(double new_end) {
        pending_.clear();
        while (next_ && rclcpp::Time(next_->header.stamp).seconds() > new_end + .5)
            advance();
    }

    template <typename Sink>
    void feed_arrivals(double deadline, Sink &sink, double delay, double jitter,
                       bool reorder, bool duplicate)
    {
        while (next_) {
            const auto sample = rclcpp::Time(next_->header.stamp).nanoseconds();
            if (sample * 1e-9 + delay > deadline) break;
            const double available = arrival(sample, delay, jitter, reorder);
            if (duplicate) pending_.emplace(available + .001, *next_);
            pending_.emplace(available, std::move(*next_));
            advance();
        }
        while (!pending_.empty() && pending_.begin()->first <= deadline) {
            sink.observe(pending_.begin()->second);
            pending_.erase(pending_.begin());
        }
    }

private:
    void advance()
    {
        uint32_t length;
        next_.reset();
        if (!read_record(source_, length)) return;
        if (length == 0 || length > 8192) throw std::runtime_error("Invalid observation length");
        rclcpp::SerializedMessage cdr(length);
        auto &data = cdr.get_rcl_serialized_message();
        if (!source_.read(reinterpret_cast<char *>(data.buffer), length))
            throw std::runtime_error("Truncated observation");
        data.buffer_length = length;
        next_.emplace();
        serializer_.deserialize_message(&cdr, &*next_);
    }

    std::ifstream source_;
    std::optional<Message> next_;
    std::multimap<double, Message> pending_;
    rclcpp::Serialization<Message> serializer_;
};

class ScanTrace {
public:
    void open(const std::filesystem::path &path, bool stability, int map_sample_stride)
    {
        if (stability) {
            stages_.open(path / "stages.csv");
            if (!stages_) throw std::runtime_error("Unable to open stage trace");
            stages_ << std::setprecision(17) << "t,lidar_rms,pred_trace_P,leg_trace_P,post_trace_P"
                    << ",leg_px,leg_py,leg_pz,leg_qx,leg_qy,leg_qz,leg_qw"
                    << ",leg_vx,leg_vy,leg_vz,leg_bgx,leg_bgy,leg_bgz,leg_bax,leg_bay,leg_baz"
                    << ",pred_pvx,pred_pvy,pred_pvz,pred_pbgx,pred_pbgy,pred_pbgz"
                    << ",leg_pvx,leg_pvy,leg_pvz,leg_pbgx,leg_pbgy,leg_pbgz\n";
        }
        if (map_sample_stride > 0) {
            map_samples_.open(path / "map_samples.bin", std::ios::binary);
            if (!map_samples_) throw std::runtime_error("Unable to open timed map samples");
        }
        fields_.open(path / "scans.csv");
        covariance_.open(path / "covariance.bin", std::ios::binary);
        if (!fields_ || !covariance_) throw std::runtime_error("Unable to open scan trace");
        fields_ << std::setprecision(17) << "t,matches,tree_points,scan_ms,shadow_ms";
        for (const char *phase : {"pred_", "post_"})
            for (const char *value : {"px", "py", "pz", "qx", "qy", "qz", "qw",
                                      "vx", "vy", "vz", "bgx", "bgy", "bgz", "bax", "bay", "baz"})
                fields_ << ',' << phase << value;
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 3; ++col)
                fields_ << ",H" << row << col;
        fields_ << '\n';
    }

    void reset()
    {
        lidar_rms_ = std::numeric_limits<double>::quiet_NaN();
        matches_ = 0;
        information_.setConstant(std::numeric_limits<double>::quiet_NaN());
    }

    void linearize(const Eigen::Ref<const Eigen::MatrixXd> &jacobian, const Eigen::VectorXd &residual)
    {
        matches_ = jacobian.rows();
        lidar_rms_ = std::sqrt(residual.squaredNorm() / matches_);
        information_.noalias() = jacobian.leftCols<3>().transpose() * jacobian.leftCols<3>() / matches_;
    }

    void frame(double time, int tree_points, double scan_seconds, double shadow_seconds,
               const state_ikfom &predicted, const state_ikfom &updated,
               const Eigen::Matrix<double, 23, 23> &covariance)
    {
        fields_ << time << ',' << matches_ << ',' << tree_points << ','
                << scan_seconds * 1000 << ',' << shadow_seconds * 1000;
        for (const auto *state : {&predicted, &updated})
        {
            write(state->pos);
            write(state->rot.coeffs());
            write(state->vel);
            write(state->bg);
            write(state->ba);
        }
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 3; ++col)
                fields_ << ',' << information_(row, col);
        fields_ << '\n';
        covariance_.write(reinterpret_cast<const char *>(covariance.data()),
                          covariance.size() * sizeof(double));
        ++count;
    }

    bool stages_enabled() const { return stages_.is_open(); }

    void stage(double time, const state_ikfom &leg,
               const Eigen::Matrix<double, 23, 1> &predicted_cov,
               const Eigen::Matrix<double, 23, 1> &leg_cov, double post_trace)
    {
        stages_ << time << ',' << lidar_rms_ << ',' << predicted_cov.sum()
                << ',' << leg_cov.sum() << ',' << post_trace;
        append(stages_, leg.pos);
        append(stages_, leg.rot.coeffs());
        append(stages_, leg.vel);
        append(stages_, leg.bg);
        append(stages_, leg.ba);
        for (const auto *diagonal : {&predicted_cov, &leg_cov}) {
            append(stages_, diagonal->segment<3>(12));
            append(stages_, diagonal->segment<3>(15));
        }
        stages_ << '\n';
    }

    void map_scan(double time, const pcl::PointCloud<pcl::PointXYZINormal> &points, int stride)
    {
        const uint32_t n = (points.size() + stride - 1) / stride;
        map_samples_.write(reinterpret_cast<const char *>(&time), sizeof(time));
        map_samples_.write(reinterpret_cast<const char *>(&n), sizeof(n));
        for (size_t i = 0; i < points.size(); i += stride) {
            const auto &point = points[i];
            const std::array<float, 3> xyz{point.x, point.y, point.z};
            map_samples_.write(reinterpret_cast<const char *>(xyz.data()), sizeof(xyz));
        }
    }

    size_t count = 0;

private:
    template<typename Vector>
    void append(std::ostream &stream, const Vector &value)
    {
        for (Eigen::Index i = 0; i < value.size(); ++i) stream << ',' << value[i];
    }

    template<typename Vector>
    void write(const Vector &value) { append(fields_, value); }

    std::ofstream fields_, stages_, map_samples_;
    double lidar_rms_;
    std::ofstream covariance_;
    Eigen::Matrix3d information_;
    int matches_ = 0;
};

}  // namespace research
