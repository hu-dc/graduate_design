#include "joint_fusion.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <stdexcept>

namespace research {
namespace {
Eigen::Matrix3d symmetric(const Eigen::Matrix3d &m) { return .5 * (m + m.transpose()); }

Eigen::Matrix3d turned(const Eigen::Matrix3d &m, double degrees) {
    const Eigen::Matrix3d q=Eigen::AngleAxisd(degrees*std::acos(-1.)/180., Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return symmetric(q*m*q.transpose());
}
}

void JointOptions::validate() const {
    if ((mode!="off" && mode!="j1" && mode!="j2" && mode!="j3" && mode!="scale") ||
        (detector!="dg1" && detector!="dg5" && detector!="g0" && detector!="g2") ||
        (timing!="previous" && timing!="pre") ||
        (direction!="true" && direction!="rot90" && direction!="scalar") ||
        history<1 || history>5 || min_matches<3 ||
        !(std::isfinite(max_age) && max_age>0.) ||
        !(std::isfinite(beta) && beta>=0. && beta<=100.) ||
        !(std::isfinite(gamma) && gamma>=0. && gamma<=1.) ||
        !(std::isfinite(scale) && scale>=1. && scale<=100.) ||
        !(std::isfinite(absolute) && absolute>=0.) ||
        !(ratio>0. && ratio<1.) || !(std::isfinite(matched_sigma) && matched_sigma>0.))
        throw std::invalid_argument("Invalid joint fusion parameters");
}

void JointGeometryCache::advance(double time) {
    if (!std::isfinite(time) || time<time_) clear();
    time_=time;
}

void JointGeometryCache::clear() {
    values_.clear();
    reset_=true;
}

void JointGeometryCache::store(JointSample sample) {
    if (values_.size()>=16) values_.pop_front();
    values_.push_back(std::move(sample));
    reset_=false;
}

JointGeometry JointGeometryCache::select(double time, std::uint64_t sequence, const std::string &frame,
    const JointOptions &options, const JointSample *pre, int lag) const {
    JointGeometry result;
    const bool current=options.timing=="pre";
    if ((current && !pre) || (!current && (lag<0 || static_cast<std::size_t>(lag)>=values_.size()))) {
        result.fallback=reset_ ? GeometryFallback::kReset : GeometryFallback::kEmpty;
        return result;
    }
    const int end=static_cast<int>(values_.size())-1-lag;
    const JointSample &recent=current ? *pre : values_[end];
    result.stamp=recent.time;
    result.age=time-recent.time;
    result.sequence=recent.sequence;
    if (recent.frame!=frame) { result.fallback=GeometryFallback::kFrame; return result; }
    if (!std::isfinite(time) || !std::isfinite(recent.time)) {
        result.fallback=GeometryFallback::kNonFinite; return result;
    }
    if (current ? (recent.time!=time || recent.sequence!=sequence) :
                  (recent.time>=time || recent.sequence>=sequence)) {
        result.fallback=GeometryFallback::kFuture; return result;
    }
    if (result.age>options.max_age) { result.fallback=GeometryFallback::kStale; return result; }
    const bool use_raw=options.detector=="g0" || options.detector=="dg1";
    const bool binary=options.detector=="dg1" || options.detector=="dg5";
    int count=0;
    const int window=current ? 1 : std::max(options.history,options.detector=="dg5" ? 5 : 1);
    for (int offset=0; offset<window && (current || end>=offset); ++offset) {
        const auto &sample=current ? recent : values_[end-offset];
        const auto &g=sample.geometry;
        if (!g.valid || g.matches<options.min_matches || sample.frame!=frame ||
            (offset>0 && time-sample.time>options.max_age+.11*(window-1))) {
            if (offset) break;
            result.fallback=GeometryFallback::kInvalid; return result;
        }
        if (!g.raw.allFinite() || !g.axes.allFinite() || !g.g2.allFinite()) {
            if (offset) break;
            result.fallback=GeometryFallback::kNonFinite; return result;
        }
        Eigen::Vector3d spectrum=g.g2;
        Eigen::Matrix3d axes=g.axes;
        if (use_raw) {
            const Eigen::Matrix3d tt=symmetric(g.raw.topLeftCorner<3,3>())/g.matches;
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(tt);
            if (solver.info()!=Eigen::Success) break;
            spectrum=solver.eigenvalues().cwiseMax(0.);
            axes=solver.eigenvectors();
        }
        if (!(axes.transpose()*axes).isApprox(Eigen::Matrix3d::Identity(),1e-8) || spectrum.minCoeff() < -1e-10) {
            if (offset) break;
            result.fallback=GeometryFallback::kSpectrum; return result;
        }
        const double limit=std::max(options.ratio*spectrum[2], options.absolute/g.matches);
        Eigen::Vector3d direction=Eigen::Vector3d::Zero(), weak=direction;
        for (int i=0;i<3;++i) {
            if (spectrum[i]>limit || (options.detector=="dg1" && i>0)) continue;
            weak[i]=1.;
            direction[i]=binary ? 1. : std::clamp(1.-spectrum[i]/std::max(limit,1e-12),0.,1.);
        }
        result.degeneracy+=axes*direction.asDiagonal()*axes.transpose();
        result.weak+=axes*weak.asDiagonal()*axes.transpose();
        result.spectrum+=spectrum;
        ++count;
    }
    if (!count) { result.fallback=GeometryFallback::kSpectrum; return result; }
    result.spectrum/=count;
    result.degeneracy=symmetric(result.degeneracy/count);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> weak(symmetric(result.weak/count));
    Eigen::Vector3d keep=Eigen::Vector3d::Zero();
    for (int i=0;i<3;++i) if (weak.eigenvalues()[i]>.5+1e-12) { keep[i]=1.; ++result.rank; }
    result.weak=symmetric(weak.eigenvectors()*keep.asDiagonal()*weak.eigenvectors().transpose());
    if (binary) result.degeneracy=result.weak;
    if (options.direction=="rot90") result.degeneracy=turned(result.degeneracy,90.);
    if (options.direction=="scalar") result.degeneracy=Eigen::Matrix3d::Identity()*(result.degeneracy.trace()/3.);
    result.fallback=GeometryFallback::kNone;
    return result;
}

Eigen::Matrix3d addDirectionalCovariance(const Eigen::Matrix3d &contact,
    const Eigen::Matrix3d &map_from_imu, const Eigen::Matrix3d &degeneracy, double magnitude) {
    if (magnitude==0.) return contact;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> basis(symmetric(degeneracy));
    const Eigen::Vector3d values=(1.-basis.eigenvalues().array().max(0.).min(1.)).matrix();
    if (values.maxCoeff()<2e-15) return contact;
    const Eigen::Matrix3d local=map_from_imu.transpose()*basis.eigenvectors();
    const Eigen::Matrix3d addition=local*(magnitude*values).asDiagonal()*local.transpose();
    return contact+symmetric(addition);
}

JointGeometry faultGeometry(JointGeometry value, const std::string &fault, double elapsed) {
    if (!value.valid() || fault.empty()) return value;
    if (fault=="missing") value.fallback=GeometryFallback::kEmpty;
    else if (fault=="false_positive" || fault=="false_negative" || fault=="rank") {
        const int cycle=static_cast<int>(elapsed*6.)%6;
        value.rank=fault=="rank" ? std::min(cycle,6-cycle) : fault=="false_positive" ? 1 : 0;
        value.weak.setZero();
        for (int i=0;i<value.rank;++i) value.weak(i,i)=1.;
        value.degeneracy=value.weak;
    } else if (fault.rfind("rotation_",0)==0) {
        const double degrees=std::stod(fault.substr(9));
        value.degeneracy=turned(value.degeneracy,degrees);
        value.weak=turned(value.weak,degrees);
    } else if (fault=="frame") value.fallback=GeometryFallback::kFrame;
    else if (fault=="nan" || fault=="inf") value.fallback=GeometryFallback::kNonFinite;
    else if (fault=="no_matches") value.fallback=GeometryFallback::kInvalid;
    return value;
}

void logJoint(std::ostream &out, const JointDiagnostic &m, const JointGeometry &g,
              const std::string &model, int dof, bool applied, int reject,
              const Eigen::Matrix3d &rotation, const Eigen::Matrix3d &physical,
              const Eigen::Matrix3d &contact, const Eigen::Matrix3d &effective,
              const Matrix23d &prior, const LegUpdateResult *u, double joint_ms, double update_ms) {
    const double nan=std::numeric_limits<double>::quiet_NaN();
    const Eigen::Matrix3d p=g.valid() ? g.weak : Eigen::Matrix3d::Zero();
    const Eigen::Matrix3d s=Eigen::Matrix3d::Identity()-p;
    const Eigen::Matrix3d cov=rotation*effective*rotation.transpose();
    out << m.time << ',' << m.scan << ',' << m.stamp << ',' << m.observation
        << ',' << g.sequence << ',' << g.stamp << ',' << g.age << ',' << static_cast<int>(g.fallback)
        << ',' << g.rank << ',' << dof << ',' << m.support << ',' << m.n_eff << ',' << m.dt_ms
        << ',' << applied << ',' << reject << ',' << (u ? u->nis : nan)
        << ',' << (g.rank>0 ? (p*cov).trace()/g.rank : nan)
        << ',' << (g.rank<3 ? (s*cov).trace()/(3-g.rank) : nan)
        << ',' << (u && u->ok ? u->gain.block<3,3>(12,0).norm() : nan);
    for (const int index : {0,12}) {
        out << ',' << (u && u->ok ? (p*u->dx.segment<3>(index)).norm() : nan)
            << ',' << (u && u->ok ? (s*u->dx.segment<3>(index)).norm() : nan);
    }
    for (const int index : {0,12}) out << ',' << (p*prior.block<3,3>(index,index)).trace();
    for (const int index : {0,12}) out << ',' << (u && u->ok ? (p*(prior.block<3,3>(index,index)-
                                                u->covariance.block<3,3>(index,index))).trace() : nan);
    out << ',' << m.geometry_ms << ',' << joint_ms << ',' << update_ms << ',' << model;
    for (int i=0;i<3;++i) out << ',' << g.spectrum[i];
    for (const auto *matrix : {&physical,&contact,&effective,&g.degeneracy,&g.weak})
        for (int i=0;i<3;++i) for (int j=0;j<3;++j) out << ',' << (*matrix)(i,j);
    out << '\n';
}
}
