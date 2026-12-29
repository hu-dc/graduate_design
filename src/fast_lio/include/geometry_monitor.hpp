#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <optional>
#include <string>

namespace research {
using GeometryMatrix = Eigen::Matrix<double, 6, 6>;
using PoseJacobian = Eigen::Matrix<double, Eigen::Dynamic, 6>;

struct GeometryOptions {
    int min_matches = 30;
    int history_scans = 1;
    double relative_threshold = .1;
    double absolute_threshold = 0.;
    double measurement_variance = .001;
};

struct GeometryResult {
    bool valid = false;
    int matches = 0;
    int candidates = 0;
    int weak_rank = 0;
    double residual_p95 = std::numeric_limits<double>::quiet_NaN();
    double translation_ratio = std::numeric_limits<double>::quiet_NaN();
    double rotation_ratio = std::numeric_limits<double>::quiet_NaN();
    double schur_error = std::numeric_limits<double>::quiet_NaN();
    double compute_ms = 0.;
    GeometryMatrix raw = GeometryMatrix::Zero();
    Eigen::Vector3d g0 = Eigen::Vector3d::Zero();
    Eigen::Vector3d g1 = Eigen::Vector3d::Zero();
    Eigen::Vector3d g2 = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotation = Eigen::Vector3d::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d projector = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d degeneracy = Eigen::Matrix3d::Zero();
};

GeometryResult inspectGeometry(const PoseJacobian &jacobian, const Eigen::VectorXd &residual,
                               int candidates, const GeometryOptions &options);

class GeometryMonitor {
public:
    explicit GeometryMonitor(const GeometryOptions &options);
    void open(const std::string &output);
    bool start(double time, int candidates);
    void preliminary(const PoseJacobian &jacobian, const Eigen::VectorXd &residual, double match_ms);
    void linearization(const Eigen::Ref<const Eigen::MatrixXd> &jacobian,
                       const Eigen::VectorXd &residual, const Eigen::Matrix3d &map_from_imu);
    bool finish();
    const GeometryResult &beforeLeg() const { return before_leg_; }
    const GeometryResult &lastIteration() const { return previous_; }
    std::uint64_t sequence() const { return sequence_; }
    void covariance(const Eigen::Matrix<double, 23, 23> &predicted,
                    const Eigen::Matrix<double, 23, 23> &after_leg,
                    const Eigen::Matrix<double, 23, 23> &after_lidar);
private:
    void write(const char *stage, const GeometryResult &scan);
    GeometryOptions options_;
    std::ofstream out_;
    std::ofstream covariance_;
    std::uint64_t sequence_ = 0;
    double time_ = -std::numeric_limits<double>::infinity();
    int candidates_ = 0;
    bool active_ = false;
    PoseJacobian last_jacobian_;
    Eigen::VectorXd last_residual_;
    GeometryResult before_leg_;
    std::optional<GeometryResult> first_;
    GeometryResult previous_;
    std::deque<Eigen::Matrix3d> projector_history_;
};
}
