#include <cmath>
#include <math.h>
#include <deque>
#include <mutex>
#include <thread>
#include <fstream>
#include <csignal>
#include <so3_math.h>
#include <Eigen/Eigen>
#include <common_lib.h>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <condition_variable>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "use-ikfom.hpp"
#include "scan_motion.hpp"
#include <filesystem>
#include <functional>
#include <string_view>

/// *************Preconfiguration

#define MAX_INI_COUNT (10)

const bool time_list(PointType &x, PointType &y) {return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
class ImuProcess
{
 public:
  using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
  using Matrix23 = Eigen::Matrix<double, 23, 23>;
  using Events = std::function<std::vector<double>(double,double)>;
  using Update = std::function<bool(double,Filter &)>;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();
  
  void Reset();
  // void Reset(double start_timestamp, const sensor_msgs::ImuConstPtr &lastimu);
  void Reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4,4) &T);
  void set_gyr_cov(const V3D &scaler);
  void set_acc_cov(const V3D &scaler);
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  Eigen::Matrix<double, 12, 12> Q;
  void Process(const MeasureGroup &meas,  esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI::Ptr pcl_un_);
  void setScanMotion(research::DeskewMode mode, Events events, Update update) {
    deskew_mode_ = mode;
    scan_events_ = std::move(events);
    scan_update_ = std::move(update);
  }
  void openMotionTrace(const std::filesystem::path &output);
  void requireMotionCoverage(bool enabled) { check_motion_coverage_=enabled; }
  void restartInitialization() { Reset(); b_first_frame_=true; }
  bool motionCovered() const { return motion_coverage_; }
  bool motionApplied() const { return motion_applied_; }
  bool guardImuCoverage(const MeasureGroup &meas,double maximum) {
    double previous=rclcpp::Time(last_imu_->header.stamp).seconds();
    bool gap=meas.imu.empty();
    for (const auto &msg : meas.imu) {
      const double stamp=rclcpp::Time(msg->header.stamp).seconds();
      const V3D a(msg->linear_acceleration.x,msg->linear_acceleration.y,msg->linear_acceleration.z);
      const V3D w(msg->angular_velocity.x,msg->angular_velocity.y,msg->angular_velocity.z);
      gap |= !a.allFinite() || !w.allFinite() || stamp<previous || stamp-previous>maximum;
      previous=stamp;
    }
    gap |= meas.lidar_end_time-previous>maximum;
    if (gap && !meas.imu.empty()) {
      last_imu_=meas.imu.back();
      last_lidar_end_time_=meas.lidar_end_time;
      acc_s_last.setZero();
      angvel_last.setZero();
    }
    return !gap;
  }
  const state_ikfom &imuOnlyState() const { return reference_state_; }
  const Matrix23 &imuOnlyCovariance() const { return reference_covariance_; }
  bool imuOnlyAvailable() const { return reference_available_; }
  const research::ScanMotion &inertialMotion() const { return reference_motion_; }
  const research::ScanMotion &assistedMotion() const { return assisted_motion_; }
  bool renderMotion(const MeasureGroup &meas, research::DeskewMode mode,
                    PointCloudXYZI &target) const;

  ofstream fout_imu;
  V3D cov_acc;
  V3D cov_gyr;
  V3D cov_acc_scale;
  V3D cov_gyr_scale;
  V3D cov_bias_gyr;
  V3D cov_bias_acc;
  double first_lidar_time;

 private:
  void IMU_init(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, int &N);
  void UndistortPcl(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI &pcl_in_out);

  PointCloudXYZI::Ptr cur_pcl_un_;
  // sensor_msgs::ImuConstPtr last_imu_;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> v_imu_;
  vector<Pose6D> IMUpose;
  vector<M3D>    v_rot_pcl_;
  M3D Lidar_R_wrt_IMU;
  V3D Lidar_T_wrt_IMU;
  V3D mean_acc;
  V3D mean_gyr;
  V3D angvel_last;
  V3D acc_s_last;
  double start_timestamp_;
  double last_lidar_end_time_;
  int    init_iter_num = 1;
  bool   b_first_frame_ = true;
  bool   imu_need_init_ = true;
  struct Step { double begin, end; input_ikfom input; };
  void updateScanMotion(const MeasureGroup &meas, Filter &filter, PointCloudXYZI &cloud,
      const std::vector<Step> &steps, const std::vector<double> &events,
      state_ikfom &initial, Matrix23 &initial_covariance);
  static research::MotionPose pose(const state_ikfom &state) {
    return {state.pos, Eigen::Quaterniond(state.rot), state.vel};
  }
  void recordMotion(double scan, const char *kind, const research::ScanMotion &motion);
  research::MotionPose originalPointPose(double offset) const;
  research::DeskewMode deskew_mode_ = research::DeskewMode::Imu;
  Events scan_events_;
  Update scan_update_;
  research::ScanMotion reference_motion_, assisted_motion_;
  state_ikfom reference_state_;
  Matrix23 reference_covariance_;
  bool reference_available_ = false;
  bool motion_coverage_=false, motion_applied_=false;
  bool check_motion_coverage_=false;
  std::ofstream motion_csv_, scan_csv_, event_csv_;
};

void ImuProcess::openMotionTrace(const std::filesystem::path &output) {
  motion_csv_.open(output / "scan_trajectory.csv");
  motion_csv_ << std::setprecision(15)
              << "scan,kind,begin,end,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
  scan_csv_.open(output / "scan_motion.csv");
  scan_csv_ << std::setprecision(15)
            << "scan,begin,integrated_from,steps,scheduled,commits,coverage,deskew_applied,ms,cache_imu\n";
  event_csv_.open(output / "scan_events.csv");
  event_csv_ << std::setprecision(15) << "scan,t,commit,stage,px,py,pz,qx,qy,qz,qw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz,trace\n";
  if (!motion_csv_ || !scan_csv_ || !event_csv_) throw std::runtime_error("Cannot open scan motion logs");
}

void ImuProcess::recordMotion(double scan, const char *kind, const research::ScanMotion &motion) {
  for (const auto &s : motion.segments()) {
    const bool continuous = std::string_view(kind) == "m2";
    const auto p = motion.at(s.begin, continuous);
    motion_csv_ << scan << ',' << kind << ',' << s.begin << ',' << s.end;
    for (double x : p.position) motion_csv_ << ',' << x;
    for (double x : p.rotation.coeffs()) motion_csv_ << ',' << x;
    for (double x : s.start.velocity) motion_csv_ << ',' << x;
    for (double x : s.gyro) motion_csv_ << ',' << x;
    motion_csv_ << '\n';
  }
  if (motion.segments().empty()) return;
  const auto &tail = motion.tail();
  motion_csv_ << scan << ',' << kind << ',' << scan << ',' << scan;
  for (double x : tail.position) motion_csv_ << ',' << x;
  for (double x : tail.rotation.coeffs()) motion_csv_ << ',' << x;
  for (double x : tail.velocity) motion_csv_ << ',' << x;
  motion_csv_ << ",0,0,0\n";
}

research::MotionPose ImuProcess::originalPointPose(double offset) const {
  if (offset <= 0. || IMUpose.size() < 2) return pose(reference_state_);
  const auto it = std::lower_bound(IMUpose.begin()+1,IMUpose.end(),offset,
    [](const Pose6D &knot, double t) { return knot.offset_time < t; });
  const auto last = it == IMUpose.end() ? it-1 : it;
  const auto &tail = *last;
  const auto &head = *(last-1);
  const double dt = offset-head.offset_time;
  const V3D position(VEC_FROM_ARRAY(head.pos)), velocity(VEC_FROM_ARRAY(head.vel));
  const V3D acceleration(VEC_FROM_ARRAY(tail.acc)), gyro(VEC_FROM_ARRAY(tail.gyr));
  M3D rotation;
  rotation << MAT_FROM_ARRAY(head.rot);
  return {position + velocity*dt + .5*acceleration*dt*dt,
          Eigen::Quaterniond(rotation*Exp(gyro,dt)),velocity+acceleration*dt};
}

bool ImuProcess::renderMotion(const MeasureGroup &meas, research::DeskewMode mode,
                              PointCloudXYZI &target) const {
  if (mode == research::DeskewMode::Imu ||
      !assisted_motion_.covers(meas.lidar_beg_time, meas.lidar_end_time) ||
      !reference_motion_.covers(meas.lidar_beg_time, meas.lidar_end_time)) return false;
  const bool original_reference=mode==research::DeskewMode::ContinuousImu;
  const auto &trajectory = original_reference ? reference_motion_ : assisted_motion_;
  const auto &assisted_tail = trajectory.tail();
  const auto &reference_tail = reference_motion_.tail();
  const Eigen::Quaterniond extrinsic(reference_state_.offset_R_L_I);
  const Eigen::Vector3d lever = reference_state_.offset_T_L_I;
  PointCloudXYZI candidate = *meas.lidar;
  std::sort(candidate.points.begin(), candidate.points.end(), time_list);
  for (auto &point : candidate) {
    const double stamp = meas.lidar_beg_time + point.curvature / 1000.;
    if (!std::isfinite(stamp) || stamp < meas.lidar_beg_time - 1e-6 ||
        stamp > meas.lidar_end_time + 1e-6) return false;
    auto motion = trajectory.at(stamp, mode != research::DeskewMode::Filter);
    if (mode == research::DeskewMode::Translation || mode == research::DeskewMode::Rotation ||
        mode == research::DeskewMode::MixedTranslation || mode == research::DeskewMode::MixedRotation) {
      const bool continuous=mode==research::DeskewMode::MixedTranslation || mode==research::DeskewMode::MixedRotation;
      const auto imu = continuous ? reference_motion_.at(stamp,true) : originalPointPose(point.curvature / 1000.);
      if (mode == research::DeskewMode::Translation || mode==research::DeskewMode::MixedTranslation)
        motion.rotation = assisted_tail.rotation * reference_tail.rotation.conjugate() * imu.rotation;
      else
        motion.position = assisted_tail.position + assisted_tail.rotation *
            (reference_tail.rotation.conjugate() * (imu.position - reference_tail.position));
    }
    const auto corrected = research::deskewPoint({point.x,point.y,point.z}, motion,
        assisted_tail, extrinsic, lever);
    if (!corrected.allFinite()) return false;
    point.x = corrected.x();
    point.y = corrected.y();
    point.z = corrected.z();
  }
  target.swap(candidate);
  return true;
}

void ImuProcess::updateScanMotion(const MeasureGroup &meas, Filter &filter, PointCloudXYZI &cloud,
    const std::vector<Step> &steps, const std::vector<double> &events,
    state_ikfom &initial, Matrix23 &initial_covariance) {
  const double started = omp_get_wtime();
  const double scan = meas.lidar_end_time;
  assisted_motion_.clear();
  size_t event = 0, commits = 0;
  if (!events.empty() && !steps.empty()) {
    filter.change_x(initial);
    filter.change_P(initial_covariance);
    auto propagate = [&](const Step &step, double begin, double end) {
      if (!(end > begin)) return;
      const auto before = filter.get_x();
      double dt = end - begin;
      // IKFoM injects dt² Q. Preserve the frozen full-step driving variance
      // budget when independent increments subdivide an IMU interval.
      Eigen::Matrix<double,12,12> noise = Q * ((step.end - step.begin) / dt);
      auto input = step.input;
      filter.predict(dt, noise, input);
      const auto &after = filter.get_x();
      assisted_motion_.append({begin,end,pose(before),pose(after),input.gyro - before.bg});
    };
    auto record_event = [&](double stamp, bool committed, const char *stage,
                            const state_ikfom &state, double trace) {
      event_csv_ << scan << ',' << stamp << ',' << committed << ',' << stage;
      for (double x : state.pos) event_csv_ << ',' << x;
      for (double x : state.rot.coeffs()) event_csv_ << ',' << x;
      for (double x : state.vel) event_csv_ << ',' << x;
      for (double x : state.bg) event_csv_ << ',' << x;
      for (double x : state.ba) event_csv_ << ',' << x;
      for (int axis = 0; axis < 3; ++axis) event_csv_ << ',' << state.grav[axis];
      event_csv_ << ',' << trace << '\n';
    };
    for (const auto &step : steps) {
      double cursor = step.begin;
      while (event < events.size() && events[event] <= step.end + 1e-9) {
        const double stamp = events[event++];
        if (stamp < cursor - 1e-9) continue;
        const double boundary = std::clamp(stamp, cursor, step.end);
        propagate(step, cursor, boundary);
        const auto before = filter.get_x();
        const double before_trace = filter.get_P().trace();
        const bool committed = scan_update_(stamp, filter);
        commits += committed;
        if (event_csv_.is_open()) {
          record_event(stamp,committed,"before",before,before_trace);
          record_event(stamp,committed,"after",filter.get_x(),filter.get_P().trace());
        }
        cursor = boundary;
      }
      propagate(step, cursor, step.end);
    }
  }
  if (commits == 0) {
    if (!events.empty() && !steps.empty()) {
      filter.change_x(reference_state_);
      filter.change_P(reference_covariance_);
    }
    assisted_motion_ = reference_motion_;
  }
  const bool coverage = assisted_motion_.covers(meas.lidar_beg_time, scan);
  reference_motion_.anchor(pose(reference_state_));
  assisted_motion_.anchor(pose(filter.get_x()));
  const bool continuous_reference = deskew_mode_ == research::DeskewMode::ContinuousImu ||
      deskew_mode_ == research::DeskewMode::MixedTranslation || deskew_mode_ == research::DeskewMode::MixedRotation;
  const bool applied = deskew_mode_ != research::DeskewMode::Imu && (commits>0 || continuous_reference) &&
      renderMotion(meas, deskew_mode_, cloud);
  motion_coverage_=coverage;
  motion_applied_=applied;
  if (scan_csv_.is_open()) {
    scan_csv_ << scan << ',' << meas.lidar_beg_time << ','
              << (steps.empty() ? scan : steps.front().begin) << ',' << steps.size() << ','
              << events.size() << ',' << commits << ',' << coverage << ',' << applied << ','
              << (omp_get_wtime() - started) * 1000. << ',' << meas.imu.size() << '\n';
    recordMotion(scan,"imu",reference_motion_);
    if (scan_events_) {
      recordMotion(scan,"m1",assisted_motion_);
      recordMotion(scan,"m2",assisted_motion_);
    }
  }
}

ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), start_timestamp_(-1)
{
  init_iter_num = 1;
  Q = process_noise_cov();
  cov_acc       = V3D(0.1, 0.1, 0.1);
  cov_gyr       = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr  = V3D(0.0001, 0.0001, 0.0001);
  cov_bias_acc  = V3D(0.0001, 0.0001, 0.0001);
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last     = Zero3d;
  acc_s_last      = Zero3d;
  Lidar_T_wrt_IMU = Zero3d;
  Lidar_R_wrt_IMU = Eye3d;
  last_imu_.reset(new sensor_msgs::msg::Imu());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() 
{
  // ROS_WARN("Reset ImuProcess");
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last       = Zero3d;
  imu_need_init_    = true;
  start_timestamp_  = -1;
  init_iter_num     = 1;
  v_imu_.clear();
  IMUpose.clear();
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::set_extrinsic(const MD(4,4) &T)
{
  Lidar_T_wrt_IMU = T.block<3,1>(0,3);
  Lidar_R_wrt_IMU = T.block<3,3>(0,0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU = rot;
}

void ImuProcess::set_gyr_cov(const V3D &scaler)
{
  cov_gyr_scale = scaler;
}

void ImuProcess::set_acc_cov(const V3D &scaler)
{
  cov_acc_scale = scaler;
}

void ImuProcess::set_gyr_bias_cov(const V3D &b_g)
{
  cov_bias_gyr = b_g;
}

void ImuProcess::set_acc_bias_cov(const V3D &b_a)
{
  cov_bias_acc = b_a;
}

void ImuProcess::IMU_init(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    first_lidar_time = meas.lidar_beg_time;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc      += (cur_acc - mean_acc) / N;
    mean_gyr      += (cur_gyr - mean_gyr) / N;

    cov_acc = cov_acc * (N - 1.0) / N + (cur_acc - mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N);
    cov_gyr = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr - mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N ++;
  }
  state_ikfom init_state = kf_state.get_x();
  init_state.grav = S2(- mean_acc / mean_acc.norm() * G_m_s2);
  
  //state_inout.rot = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));
  init_state.bg  = mean_gyr;
  init_state.offset_T_L_I = Lidar_T_wrt_IMU;
  init_state.offset_R_L_I = Lidar_R_wrt_IMU;
  kf_state.change_x(init_state);

  esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_P = kf_state.get_P();
  init_P.setIdentity();
  init_P(6,6) = init_P(7,7) = init_P(8,8) = 0.00001;
  init_P(9,9) = init_P(10,10) = init_P(11,11) = 0.00001;
  init_P(15,15) = init_P(16,16) = init_P(17,17) = 0.0001;
  init_P(18,18) = init_P(19,19) = init_P(20,20) = 0.001;
  init_P(21,21) = init_P(22,22) = 0.00001; 
  kf_state.change_P(init_P);
  last_imu_ = meas.imu.back();

}

void ImuProcess::UndistortPcl(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI &pcl_out)
{
  /*** add the imu of the last frame-tail to the of current frame-head ***/
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu_);
  const double &imu_beg_time = rclcpp::Time(v_imu.front()->header.stamp).seconds();
  const double &imu_end_time = rclcpp::Time(v_imu.back()->header.stamp).seconds();
  const double &pcl_beg_time = meas.lidar_beg_time;
  const double &pcl_end_time = meas.lidar_end_time;
  const bool trace_motion = scan_csv_.is_open() || bool(scan_events_) || check_motion_coverage_ ||
      deskew_mode_!=research::DeskewMode::Imu;
  const double start = last_lidar_end_time_;
  const auto events = scan_events_ && pcl_end_time > start
      ? scan_events_(start,pcl_end_time) : std::vector<double>{};
  Matrix23 initial_covariance;
  if (!events.empty()) initial_covariance = kf_state.get_P();
  state_ikfom initial = kf_state.get_x();
  std::vector<Step> steps;
  reference_motion_.clear();
  auto remember = [&](double from, double to, const input_ikfom &input, const state_ikfom &before) {
    if (!trace_motion || !(to > from)) return;
    steps.push_back({from,to,input});
    reference_motion_.append({from,to,pose(before),pose(kf_state.get_x()),input.gyro - before.bg});
  };
  
  /*** sort point clouds by offset time ***/
  pcl_out = *(meas.lidar);
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  // cout<<"[ IMU Process ]: Process lidar from "<<pcl_beg_time<<" to "<<pcl_end_time<<", " \
  //          <<meas.imu.size()<<" imu msgs from "<<imu_beg_time<<" to "<<imu_end_time<<endl;

  /*** Initialize IMU pose ***/
  state_ikfom imu_state = kf_state.get_x();
  IMUpose.clear();
  IMUpose.push_back(set_pose6d(0.0, acc_s_last, angvel_last, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix()));

  /*** forward propagation at each imu point ***/
  V3D angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
  M3D R_imu;

  double dt = 0;

  input_ikfom in;
  for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++)
  {
    auto &&head = *(it_imu);
    auto &&tail = *(it_imu + 1);

    double tail_stamp = rclcpp::Time(tail->header.stamp).seconds();
    double head_stamp = rclcpp::Time(head->header.stamp).seconds();

    if (tail_stamp < last_lidar_end_time_)    continue;
    
    angvel_avr<<0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
                0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
                0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    acc_avr   <<0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
                0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
                0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

    // fout_imu << setw(10) << head->header.stamp.toSec() - first_lidar_time << " " << angvel_avr.transpose() << " " << acc_avr.transpose() << endl;

    acc_avr     = acc_avr * G_m_s2 / mean_acc.norm(); // - state_inout.ba;

    if(head_stamp < last_lidar_end_time_)
    {
      dt = tail_stamp - last_lidar_end_time_;
      // dt = tail->header.stamp.toSec() - pcl_beg_time;
    }
    else
    {
      dt = tail_stamp - head_stamp;
    }
    
    in.acc = acc_avr;
    in.gyro = angvel_avr;
    Q.block<3, 3>(0, 0).diagonal() = cov_gyr;
    Q.block<3, 3>(3, 3).diagonal() = cov_acc;
    Q.block<3, 3>(6, 6).diagonal() = cov_bias_gyr;
    static const bool freeze_acc=std::getenv("E_MODE") && std::string(std::getenv("E_MODE")).find("fixa")!=std::string::npos;
    Q.block<3, 3>(9, 9).diagonal() = cov_bias_acc;
    if (freeze_acc) Q.block<3,3>(9,9).setZero();
    kf_state.predict(dt, Q, in);
    remember(std::max(head_stamp,start),tail_stamp,in,imu_state);

    /* save the poses at each IMU measurements */
    imu_state = kf_state.get_x();
    angvel_last = angvel_avr - imu_state.bg;
    acc_s_last  = imu_state.rot * (acc_avr - imu_state.ba);
    for(int i=0; i<3; i++)
    {
      acc_s_last[i] += imu_state.grav[i];
    }
    double &&offs_t = tail_stamp - pcl_beg_time;
    IMUpose.push_back(set_pose6d(offs_t, acc_s_last, angvel_last, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix()));
  }

  /*** calculated the pos and attitude prediction at the frame-end ***/
  dt = pcl_end_time - imu_end_time;
  kf_state.predict(dt, Q, in);
  remember(imu_end_time,pcl_end_time,in,imu_state);
  
  imu_state = kf_state.get_x();
  last_imu_ = meas.imu.back();
  last_lidar_end_time_ = pcl_end_time;

  /*** undistort each lidar point (backward propagation) ***/
  if (pcl_out.points.begin() == pcl_out.points.end()) return;
  auto it_pcl = pcl_out.points.end() - 1;
  for (auto it_kp = IMUpose.end() - 1; it_kp != IMUpose.begin(); it_kp--)
  {
    auto head = it_kp - 1;
    auto tail = it_kp;
    R_imu<<MAT_FROM_ARRAY(head->rot);
    // cout<<"head imu acc: "<<acc_imu.transpose()<<endl;
    vel_imu<<VEC_FROM_ARRAY(head->vel);
    pos_imu<<VEC_FROM_ARRAY(head->pos);
    acc_imu<<VEC_FROM_ARRAY(tail->acc);
    angvel_avr<<VEC_FROM_ARRAY(tail->gyr);

    for(; it_pcl->curvature / double(1000) > head->offset_time; it_pcl --)
    {
      dt = it_pcl->curvature / double(1000) - head->offset_time;

      /* Transform to the 'end' frame, using only the rotation
       * Note: Compensation direction is INVERSE of Frame's moving direction
       * So if we want to compensate a point at timestamp-i to the frame-e
       * P_compensate = R_imu_e ^ T * (R_i * P_i + T_ei) where T_ei is represented in global frame */
      M3D R_i(R_imu * Exp(angvel_avr, dt));
      
      V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
      V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos);
      V3D P_compensate = imu_state.offset_R_L_I.conjugate() * (imu_state.rot.conjugate() * (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei) - imu_state.offset_T_L_I);// not accurate!
      
      // save Undistorted points and their rotation
      it_pcl->x = P_compensate(0);
      it_pcl->y = P_compensate(1);
      it_pcl->z = P_compensate(2);

      if (it_pcl == pcl_out.points.begin()) break;
    }
  }
  if (trace_motion) {
    reference_available_ = true;
    reference_state_ = kf_state.get_x();
    reference_covariance_ = kf_state.get_P();
    updateScanMotion(meas,kf_state,pcl_out,steps,events,initial,initial_covariance);
  }
}

void ImuProcess::Process(const MeasureGroup &meas,  esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI::Ptr cur_pcl_un_)
{
  double t1,t2,t3;
  reference_available_ = false;
  motion_coverage_=motion_applied_=false;
  t1 = omp_get_wtime();

  if(meas.imu.empty()) {return;};
  assert(meas.lidar != nullptr);

  if (imu_need_init_)
  {
    /// The very first lidar frame
    IMU_init(meas, kf_state, init_iter_num);

    imu_need_init_ = true;
    
    last_imu_   = meas.imu.back();

    state_ikfom imu_state = kf_state.get_x();
    if (init_iter_num > MAX_INI_COUNT)
    {
      cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2);
      imu_need_init_ = false;
      last_lidar_end_time_ = meas.lidar_end_time;

      cov_acc = cov_acc_scale;
      cov_gyr = cov_gyr_scale;
      std::cout << "IMU Initial Done" << std::endl;
      // ROS_INFO("IMU Initial Done: Gravity: %.4f %.4f %.4f %.4f; state.bias_g: %.4f %.4f %.4f; acc covarience: %.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f",\
      //          imu_state.grav[0], imu_state.grav[1], imu_state.grav[2], mean_acc.norm(), cov_bias_gyr[0], cov_bias_gyr[1], cov_bias_gyr[2], cov_acc[0], cov_acc[1], cov_acc[2], cov_gyr[0], cov_gyr[1], cov_gyr[2]);
    }

    return;
  }

  if (scan_events_ && meas.lidar_end_time <= last_lidar_end_time_) {
    cur_pcl_un_->clear();
    if (meas.lidar_end_time < last_lidar_end_time_ - .5) {
      last_lidar_end_time_ = meas.lidar_end_time;
      last_imu_ = meas.imu.back();
      acc_s_last.setZero();
      angvel_last.setZero();
      scan_events_(last_lidar_end_time_,last_lidar_end_time_);
    }
    return;
  }
  UndistortPcl(meas, kf_state, *cur_pcl_un_);

  t2 = omp_get_wtime();
  t3 = omp_get_wtime();
  
  // cout<<"[ IMU Process ]: Time: "<<t3 - t1<<endl;
}
