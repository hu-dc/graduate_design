#pragma once

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <pcl/io/pcd_io.h>
#include "geometry_monitor.hpp"

namespace research {

class FrontendKeyframes {
public:
  void open(const std::filesystem::path &directory, std::string version,
            double displacement, double rotation, double min_dt, double max_dt, int points) {
    if (!(displacement>0. && rotation>0. && min_dt>0. && max_dt>=min_dt && points>5))
      throw std::invalid_argument("Invalid keyframe constraints");
    path_=directory;
    version_=std::move(version);
    displacement_=displacement; rotation_=rotation; min_dt_=min_dt; max_dt_=max_dt; points_=points;
    std::filesystem::create_directories(path_/"clouds");
    csv_.open(path_/"keyframes.csv");
    if (!csv_) throw std::runtime_error("Unable to open keyframe manifest");
    csv_ << std::setprecision(16)
         << "id,stamp_ns,map_epoch,frame_id,odom_frame,cloud_local,frontend_version,deskew,matched,residual_p95,"
            "geometry_valid,weak_rank,leg_valid_ratio,raw_leg_cov_valid,angular_rms,roll_range,pitch_range";
    for (const char *name : {"p","q","relative_p","relative_q","lidar_in_imu_p","lidar_in_imu_q"})
      for (const char axis : std::string_view(std::string_view(name).back()=='q' ? "xyzw" : "xyz"))
        csv_ << ',' << name << axis;
    for (int i=0;i<3;++i) csv_ << ",translation_eig" << i;
    for (int i=0;i<3;++i) csv_ << ",rotation_eig" << i;
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) csv_ << ",weak" << i << j;
    for (int i=0;i<6;++i) for (int j=0;j<6;++j) csv_ << ",pose_cov" << i << j;
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) csv_ << ",raw_leg_cov" << i << j;
    csv_ << '\n';
  }
  bool enabled() const { return csv_.is_open(); }

  template <typename State,typename Matrix,typename Cloud>
  void record(double time,unsigned epoch,const std::string &odom,const std::string &frame,
              const std::string &deskew,bool covered,const State &state,const Matrix &cov,
              const Cloud &cloud,const GeometryResult &geometry,int matched,double valid_ratio,
              const std::optional<Eigen::Matrix3d> &raw_leg_cov,double angular_rms,
              double roll_range,double pitch_range) {
    if (!enabled() || !covered || static_cast<int>(cloud.size())<points_) return;
    const Eigen::Quaterniond q(state.rot), ext(state.offset_R_L_I);
    const Eigen::Vector3d p=state.pos;
    if (!p.allFinite() || !q.coeffs().allFinite() || !cov.allFinite()) return;
    if (epoch!=previous_epoch_) previous_.reset();
    Eigen::Vector3d delta=Eigen::Vector3d::Zero();
    Eigen::Quaterniond rotation=Eigen::Quaterniond::Identity();
    if (previous_) {
      delta=previous_->q.conjugate()*(p-previous_->p);
      rotation=previous_->q.conjugate()*q;
      const double dt=time-previous_->time;
      if (dt<min_dt_ || (dt<max_dt_ && delta.norm()<displacement_ &&
          rotation.angularDistance(Eigen::Quaterniond::Identity())<rotation_)) return;
    }
    const auto relative="clouds/"+std::to_string(id_)+".pcd";
    const auto temp=path_/(relative+".tmp");
    if (pcl::io::savePCDFileBinary(temp.string(),cloud)!=0)
      throw std::runtime_error("Failed to save keyframe PCD");
    std::filesystem::rename(temp,path_/relative);
    csv_ << id_++ << ',' << std::llround(time*1e9) << ',' << epoch << ',' << frame << ',' << odom
         << ',' << relative << ',' << version_ << ',' << deskew << ',' << matched << ','
         << geometry.residual_p95 << ',' << geometry.valid << ',' << geometry.weak_rank
         << ',' << valid_ratio << ',' << raw_leg_cov.has_value() << ',' << angular_rms
         << ',' << roll_range << ',' << pitch_range;
    for (double x : p) csv_ << ',' << x;
    for (double x : q.coeffs()) csv_ << ',' << x;
    for (double x : delta) csv_ << ',' << x;
    for (double x : rotation.coeffs()) csv_ << ',' << x;
    for (double x : state.offset_T_L_I) csv_ << ',' << x;
    for (double x : ext.coeffs()) csv_ << ',' << x;
    for (double x : geometry.g2) csv_ << ',' << x;
    for (double x : geometry.rotation) csv_ << ',' << x;
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) csv_ << ',' << geometry.projector(i,j);
    for (int i=0;i<6;++i) for (int j=0;j<6;++j) csv_ << ',' << cov(i,j);
    for (int i=0;i<3;++i) for (int j=0;j<3;++j)
      csv_ << ',' << (raw_leg_cov ? (*raw_leg_cov)(i,j) : std::numeric_limits<double>::quiet_NaN());
    csv_ << '\n';
    previous_=Pose{time,p,q};
    previous_epoch_=epoch;
  }

private:
  struct Pose { double time; Eigen::Vector3d p; Eigen::Quaterniond q; };
  std::optional<Pose> previous_;
  unsigned previous_epoch_=0;
  std::uint64_t id_=0;
  std::filesystem::path path_;
  std::string version_;
  std::ofstream csv_;
  double displacement_=.5,rotation_=.1745,min_dt_=.5,max_dt_=2.;
  int points_=100;
};
} // namespace research
