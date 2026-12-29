#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace research {

enum class DeskewMode { Imu, Filter, Continuous, Translation, Rotation, ContinuousImu, MixedTranslation, MixedRotation };

inline DeskewMode deskewMode(const std::string &name) {
    if (name == "imu") return DeskewMode::Imu;
    if (name == "filter") return DeskewMode::Filter;
    if (name == "continuous") return DeskewMode::Continuous;
    if (name == "translation") return DeskewMode::Translation;
    if (name == "rotation") return DeskewMode::Rotation;
    if (name == "continuous_imu") return DeskewMode::ContinuousImu;
    if (name == "continuous_translation") return DeskewMode::MixedTranslation;
    if (name == "continuous_rotation") return DeskewMode::MixedRotation;
    throw std::invalid_argument("Unknown scan_motion.deskew");
}

struct MotionPose {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

struct MotionSegment {
    double begin, end;
    MotionPose start, finish;
    Eigen::Vector3d gyro;
};

class ScanMotion {
public:
    void clear() { segments_.clear(); filter_.clear(); continuous_.clear(); }
    void append(const MotionSegment &segment) { segments_.push_back(segment); }
    const auto &segments() const { return segments_; }
    bool covers(double begin, double end) const {
        if (segments_.empty() || begin < segments_.front().begin - 1e-6 ||
            end > segments_.back().end + 1e-6) return false;
        double previous = segments_.front().begin;
        for (const auto &s : segments_) {
            if (std::abs(s.begin - previous) > 1e-6 || !(s.end > s.begin) ||
                !finite(s.start) || !finite(s.finish) || !s.gyro.allFinite()) return false;
            previous = s.end;
        }
        return true;
    }
    void anchor(const MotionPose &tail) {
        filter_.resize(segments_.size() + 1);
        continuous_.resize(segments_.size() + 1);
        filter_.back() = continuous_.back() = tail;
        for (size_t i = segments_.size(); i-- > 0;) {
            const auto &s = segments_[i];
            filter_[i] = filter_[i + 1];
            continuous_[i] = continuous_[i + 1];
            filter_[i].position -= s.finish.position - s.start.position;
            filter_[i].rotation = (filter_[i].rotation *
                s.finish.rotation.conjugate() * s.start.rotation).normalized();
            const double dt = s.end - s.begin;
            continuous_[i].position -= .5 * dt * (s.start.velocity + s.finish.velocity);
            continuous_[i].rotation = (continuous_[i].rotation * delta(s.gyro, -dt)).normalized();
        }
    }
    MotionPose at(double time, bool continuous) const {
        const auto it = std::lower_bound(segments_.begin(), segments_.end(), time,
            [](const MotionSegment &s, double t) { return s.end < t; });
        const size_t i = std::min(static_cast<size_t>(it - segments_.begin()), segments_.size() - 1);
        const auto &s = segments_[i];
        const auto &nodes = continuous ? continuous_ : filter_;
        const double dt = s.end - s.begin;
        const double u = std::clamp((time - s.begin) / dt, 0., 1.);
        MotionPose result;
        result.velocity = s.start.velocity + u * (s.finish.velocity - s.start.velocity);
        if (continuous) {
            result.position = nodes[i].position + .5 * u * dt * (s.start.velocity + result.velocity);
            result.rotation = (nodes[i].rotation * delta(s.gyro, u * dt)).normalized();
        } else {
            result.position = nodes[i].position + u * (nodes[i + 1].position - nodes[i].position);
            result.rotation = nodes[i].rotation.slerp(u, nodes[i + 1].rotation);
        }
        return result;
    }
    const MotionPose &tail() const { return continuous_.back(); }

private:
    static bool finite(const MotionPose &p) {
        return p.position.allFinite() && p.velocity.allFinite() && p.rotation.coeffs().allFinite() &&
            std::abs(p.rotation.squaredNorm() - 1.) < 1e-5;
    }
    static Eigen::Quaterniond delta(const Eigen::Vector3d &gyro, double dt) {
        const double norm = gyro.norm();
        if (norm == 0.) return Eigen::Quaterniond::Identity();
        return Eigen::Quaterniond(Eigen::AngleAxisd(norm * dt, gyro / norm));
    }
    std::vector<MotionSegment> segments_;
    std::vector<MotionPose> filter_, continuous_;
};

inline Eigen::Vector3d deskewPoint(const Eigen::Vector3d &point, const MotionPose &at,
    const MotionPose &tail, const Eigen::Quaterniond &lidar_to_imu, const Eigen::Vector3d &lever) {
    return lidar_to_imu.conjugate() *
        (tail.rotation.conjugate() * (at.rotation * (lidar_to_imu * point + lever) +
         at.position - tail.position) - lever);
}

}  // namespace research
