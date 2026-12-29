#include "geometry_monitor.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <stdexcept>

namespace research {
namespace {
constexpr double rank_tolerance = 1e-8;
using Clock = std::chrono::steady_clock;

Eigen::Matrix3d symmetric(const Eigen::Matrix3d &value)
{
    return (value + value.transpose()) * .5;
}

Eigen::Matrix3d inverseRange(const Eigen::Matrix3d &value)
{
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(value);
    const auto lambda = eigen.eigenvalues();
    const double floor = lambda.maxCoeff() * rank_tolerance;
    Eigen::Vector3d inverse = Eigen::Vector3d::Zero();
    for (int i = 0; i < 3; ++i)
        if (lambda[i] > floor) inverse[i] = 1. / lambda[i];
    return eigen.eigenvectors() * inverse.asDiagonal() * eigen.eigenvectors().transpose();
}

void fieldNames(std::ostream &out, const std::string &prefix, int size)
{
    for (int i = 0; i < size; ++i)
        for (int j = 0; j < size; ++j) out << ',' << prefix << i << j;
}

template <class Derived>
void fields(std::ostream &out, const Eigen::MatrixBase<Derived> &matrix)
{
    for (int i = 0; i < matrix.rows(); ++i)
        for (int j = 0; j < matrix.cols(); ++j) out << ',' << matrix(i, j);
}
}

GeometryResult inspectGeometry(const PoseJacobian &jacobian, const Eigen::VectorXd &residual,
                               int candidates, const GeometryOptions &options)
{
    const auto start = Clock::now();
    GeometryResult out;
    out.matches = jacobian.rows();
    out.candidates = candidates;
    if (out.matches < options.min_matches || out.matches != residual.size() ||
        !jacobian.allFinite() || !residual.allFinite()) return out;

    const double whiten = 1. / std::sqrt(options.measurement_variance);
    const Eigen::MatrixXd at = jacobian.leftCols<3>() * whiten;
    const Eigen::MatrixXd ar = jacobian.rightCols<3>() * whiten;
    const Eigen::Matrix3d tt = at.transpose() * at;
    const Eigen::Matrix3d rr = ar.transpose() * ar;
    const Eigen::Matrix3d tr = at.transpose() * ar;
    out.raw << tt, tr, tr.transpose(), rr;
    const double n = out.matches;
    const Eigen::Matrix3d g1 = symmetric((tt - tr * inverseRange(rr) * tr.transpose()) / n);
    // The Gram eigensolver and the SVD use the same threshold on squared singular values.
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(ar, Eigen::ComputeThinU);
    svd.setThreshold(std::sqrt(rank_tolerance));
    const auto q = svd.matrixU().leftCols(svd.rank());
    const Eigen::MatrixXd residual_t = at - q * (q.transpose() * at);
    const Eigen::Matrix3d g2 = residual_t.transpose() * residual_t / n;
    const Eigen::Matrix3d rot = symmetric((rr - tr.transpose() * inverseRange(tt) * tr) / n);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e0(tt / n), e1(g1), e2(g2), er(rot);
    if (e0.info() != Eigen::Success || e1.info() != Eigen::Success ||
        e2.info() != Eigen::Success || er.info() != Eigen::Success) return out;
    out.g0 = e0.eigenvalues().cwiseMax(0.);
    out.g1 = e1.eigenvalues().cwiseMax(0.);
    out.g2 = e2.eigenvalues().cwiseMax(0.);
    out.rotation = er.eigenvalues().cwiseMax(0.);
    out.axes = e2.eigenvectors();
    out.translation_ratio = out.g2[0] / std::max(out.g2[2], 1e-12);
    out.rotation_ratio = out.rotation[0] / std::max(out.rotation[2], 1e-12);
    out.schur_error = (g1 - g2).norm() / std::max(g2.norm(), 1.);
    const double limit = std::max(options.relative_threshold * out.g2[2], options.absolute_threshold / n);
    for (int i = 0; i < 3; ++i) {
        if (out.g2[i] > limit) continue;
        const Eigen::Matrix3d basis = out.axes.col(i) * out.axes.col(i).transpose();
        out.projector += basis;
        out.degeneracy += (1. - out.g2[i] / std::max(limit, 1e-12)) * basis;
        ++out.weak_rank;
    }
    Eigen::VectorXd absolute = residual.cwiseAbs();
    auto p95 = absolute.data() + static_cast<int>(.95 * (n - 1));
    std::nth_element(absolute.data(), p95, absolute.data() + absolute.size());
    out.residual_p95 = *p95;
    out.valid = true;
    out.compute_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    return out;
}

GeometryMonitor::GeometryMonitor(const GeometryOptions &options) : options_(options)
{
    if (options.min_matches < 3 || options.history_scans < 1 || options.history_scans > 5 ||
        !(options.relative_threshold > 0. && options.relative_threshold < 1.) ||
        !(std::isfinite(options.absolute_threshold) && options.absolute_threshold >= 0.) ||
        !(std::isfinite(options.measurement_variance) && options.measurement_variance > 0.))
        throw std::invalid_argument("Invalid geometry monitor parameters");
}

void GeometryMonitor::open(const std::string &output)
{
    if (output.empty()) return;
    out_.open(output + "/geometry_shadow.csv");
    covariance_.open(output + "/geometry_covariance.csv");
    if (!out_ || !covariance_) throw std::runtime_error("Could not open geometry diagnostics");
    out_ << std::setprecision(17)
         << "t,scan_id,stage,valid,matches,candidates,rank,ratio,ratio_rot,p95,schur_error,ms";
    for (const auto *prefix : {"g0", "g1", "g2", "rot"})
        for (int i = 0; i < 3; ++i) out_ << ',' << prefix << i;
    fieldNames(out_, "axis", 3);
    fieldNames(out_, "pi", 3);
    fieldNames(out_, "d", 3);
    fieldNames(out_, "information", 6);
    out_ << '\n';
    covariance_ << std::setprecision(17) << "t,scan_id";
    for (const auto *stage : {"pred_", "leg_", "post_"})
        for (const auto *block : {"pp", "pv", "vv"}) fieldNames(covariance_, std::string(stage) + block, 3);
    covariance_ << '\n';
}

bool GeometryMonitor::start(double time, int candidates)
{
    active_ = std::isfinite(time) && time != time_;
    if (!active_) return false;
    if (time < time_) {
        projector_history_.clear();
        previous_ = {};
    }
    ++sequence_;
    time_ = time;
    candidates_ = candidates;
    before_leg_ = {};
    first_.reset();
    last_jacobian_.resize(0, 6);
    return true;
}

void GeometryMonitor::preliminary(const PoseJacobian &jacobian, const Eigen::VectorXd &residual, double match_ms)
{
    if (!active_) return;
    before_leg_ = inspectGeometry(jacobian, residual, candidates_, options_);
    before_leg_.compute_ms += match_ms;
    if (!before_leg_.valid) {
        projector_history_.clear();
        return;
    }
    projector_history_.push_back(before_leg_.projector);
    if (static_cast<int>(projector_history_.size()) > options_.history_scans) projector_history_.pop_front();
    if (options_.history_scans == 1) return;
    Eigen::Matrix3d mean = Eigen::Matrix3d::Zero();
    for (const auto &projector : projector_history_) mean += projector;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(mean / projector_history_.size());
    before_leg_.projector.setZero();
    before_leg_.weak_rank = 0;
    for (int i = 0; i < 3; ++i) {
        if (eigen.eigenvalues()[i] <= .5) continue;
        before_leg_.projector += eigen.eigenvectors().col(i) * eigen.eigenvectors().col(i).transpose();
        ++before_leg_.weak_rank;
    }
}

void GeometryMonitor::linearization(const Eigen::Ref<const Eigen::MatrixXd> &jacobian,
                                    const Eigen::VectorXd &residual, const Eigen::Matrix3d &map_from_imu)
{
    if (!active_ || jacobian.rows() < options_.min_matches) return;
    last_jacobian_.resize(jacobian.rows(), 6);
    last_jacobian_.leftCols<3>() = jacobian.leftCols<3>();
    last_jacobian_.rightCols<3>() = jacobian.middleCols<3>(3) * map_from_imu.transpose();
    last_residual_ = residual;
    if (!first_) first_ = inspectGeometry(last_jacobian_, last_residual_, candidates_, options_);
}

bool GeometryMonitor::finish()
{
    if (!active_) return false;
    active_ = false;
    write("previous", previous_);
    write("pre_leg", before_leg_);
    write("first", first_.value_or(GeometryResult{}));
    previous_ = last_jacobian_.rows() ? inspectGeometry(last_jacobian_, last_residual_, candidates_, options_)
                                     : GeometryResult{};
    write("final", previous_);
    return true;
}

void GeometryMonitor::write(const char *stage, const GeometryResult &scan)
{
    if (!out_) return;
    out_ << time_ << ',' << sequence_ << ',' << stage << ',' << scan.valid << ',' << scan.matches
         << ',' << scan.candidates << ',' << scan.weak_rank << ',' << scan.translation_ratio
         << ',' << scan.rotation_ratio << ',' << scan.residual_p95 << ',' << scan.schur_error << ',' << scan.compute_ms;
    for (const auto *v : {&scan.g0, &scan.g1, &scan.g2, &scan.rotation}) fields(out_, *v);
    for (const auto *m : {&scan.axes, &scan.projector, &scan.degeneracy}) fields(out_, *m);
    fields(out_, scan.raw);
    out_ << '\n';
}

void GeometryMonitor::covariance(const Eigen::Matrix<double, 23, 23> &predicted,
                                 const Eigen::Matrix<double, 23, 23> &after_leg,
                                 const Eigen::Matrix<double, 23, 23> &after_lidar)
{
    if (!covariance_) return;
    covariance_ << time_ << ',' << sequence_;
    for (const auto *matrix : {&predicted, &after_leg, &after_lidar}) {
        fields(covariance_, matrix->block<3, 3>(0, 0));
        fields(covariance_, matrix->block<3, 3>(0, 12));
        fields(covariance_, matrix->block<3, 3>(12, 12));
    }
    covariance_ << '\n';
}
}
