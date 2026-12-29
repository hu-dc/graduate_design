#pragma once

#include "geometry_monitor.hpp"
#include "leg_fusion_update.hpp"

#include <deque>
#include <string>

namespace research {
enum class GeometryFallback { kNone, kEmpty, kInvalid, kStale, kFuture, kFrame, kNonFinite, kSpectrum, kReset };

struct JointOptions {
    std::string mode{"off"};
    std::string detector{"g2"};
    std::string timing{"previous"};
    std::string direction{"true"};
    double beta{1.}, gamma{.0002}, scale{1.};
    double ratio{.2}, absolute{16000.}, max_age{.25};
    double matched_sigma{.014245561551421506};
    int history{1}, min_matches{30};
    bool shadow{false};
    void validate() const;
};

struct JointSample {
    GeometryResult geometry;
    double time = 0.;
    std::uint64_t sequence = 0;
    std::string frame;
};

struct JointGeometry {
    GeometryFallback fallback{GeometryFallback::kEmpty};
    double stamp{std::numeric_limits<double>::quiet_NaN()};
    double age{std::numeric_limits<double>::quiet_NaN()};
    std::uint64_t sequence{0};
    int rank{0};
    Eigen::Vector3d spectrum{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d degeneracy{Eigen::Matrix3d::Zero()};
    Eigen::Matrix3d weak{Eigen::Matrix3d::Zero()};
    bool valid() const { return fallback==GeometryFallback::kNone; }
};

class JointGeometryCache {
public:
    void advance(double time);
    void clear();
    void store(JointSample sample);
    JointGeometry select(double time, std::uint64_t sequence, const std::string &frame,
                         const JointOptions &options, const JointSample *pre = nullptr,
                         int lag = 0) const;
private:
    std::deque<JointSample> values_;
    double time_ = -std::numeric_limits<double>::infinity();
    bool reset_ = false;
};

Eigen::Matrix3d addDirectionalCovariance(const Eigen::Matrix3d &contact,
    const Eigen::Matrix3d &map_from_imu, const Eigen::Matrix3d &degeneracy, double magnitude);
JointGeometry faultGeometry(JointGeometry value, const std::string &fault, double elapsed);

struct JointDiagnostic {
    double time, dt_ms, n_eff, geometry_ms;
    std::uint64_t scan, observation;
    std::int64_t stamp;
    int support;
};
void logJoint(std::ostream &out, const JointDiagnostic &meta, const JointGeometry &geometry,
              const std::string &model, int dof, bool applied, int reject,
              const Eigen::Matrix3d &rotation, const Eigen::Matrix3d &physical,
              const Eigen::Matrix3d &contact, const Eigen::Matrix3d &effective,
              const Matrix23d &prior, const LegUpdateResult *update, double joint_ms, double update_ms);
}
