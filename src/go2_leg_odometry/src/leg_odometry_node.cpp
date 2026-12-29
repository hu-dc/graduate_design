#include "go2_leg_odometry/estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <unitree_go/msg/low_state.hpp>
#include <urdf/model.h>

#include "go2_leg_odometry/msg/leg_diagnostics.hpp"
#include "go2_leg_odometry/msg/leg_state.hpp"
#include "go2_leg_odometry/msg/leg_velocity.hpp"
#include "go2_leg_odometry/single_support_gate.hpp"
#include "go2_leg_odometry/velocity_transform.hpp"
#include "go2_leg_odometry/velocity_bias.hpp"
#include "go2_leg_odometry/velocity_covariance.hpp"

namespace go2_leg_odometry {
namespace {

using SteadyClock = std::chrono::steady_clock;
using Force = std::array<double, kLegCount>;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

template<class Message>
void assign_xyz(Message &message, const Eigen::Vector3d &v) {
  message.x = v.x();
  message.y = v.y();
  message.z = v.z();
}

int64_t nanoseconds(const builtin_interfaces::msg::Time &stamp) {
  return int64_t{stamp.sec} * 1'000'000'000 + stamp.nanosec;
}

template<class Value>
void erase_before(std::map<int64_t, Value> &series, int64_t stamp) {
  series.erase(series.begin(), series.lower_bound(stamp));
}

struct Imu {
  Eigen::Vector3d gyro = Eigen::Vector3d::Constant(kNaN);
  Eigen::Quaterniond attitude{kNaN, 0., 0., 0.};
  Eigen::Vector3d acceleration = Eigen::Vector3d::Constant(kNaN);
};

struct JointSample {
  Joints q;
  Joints dq;
  SteadyClock::time_point arrival = SteadyClock::now();
};

}  // namespace

class LegOdometryNode : public rclcpp::Node {
public:
  LegOdometryNode() : Node("go2_leg_odometry") {
    replay_input_ = declare_parameter("research.input", std::string());
    replay_output_ = declare_parameter("research.output", std::string());
    mode_ = declare_parameter("input", std::string("lowstate"));
    base_frame_ = declare_parameter("base_frame", std::string("base"));
    imu_frame_ = declare_parameter("imu_frame", std::string("imu"));
    imu_output_frame_ = declare_parameter("imu_output_frame",
        mode_ == "lowstate" ? std::string("go2_fastlio2/imu") : imu_frame_);
    odom_frame_ = declare_parameter("odom_frame_prefix", std::string("leg_odom"));
    method_ = declare_parameter("method", 4);
    if (method_ < 0 || method_ > 4) {
      throw std::invalid_argument("method must be in [0, 4]: K0-K3, or 4 for K4 + bias + R3");
    }
    const auto bias = declare_parameter("gyro_bias_imu", std::vector<double>{0., 0., 0.});
    if (bias.size() != 3 || !Eigen::Map<const Eigen::Vector3d>(bias.data()).allFinite()) {
      throw std::invalid_argument("gyro_bias_imu requires three finite values");
    }
    gyro_bias_ = Eigen::Map<const Eigen::Vector3d>(bias.data());
    const std::string urdf_path = declare_parameter("urdf_path", std::string());
    urdf::Model model;
    if (urdf_path.empty() || !model.initFile(urdf_path)) {
      throw std::invalid_argument("Supply a readable Go2 URDF via urdf_path");
    }
    base_from_imu_ = Go2Kinematics::fixed_transform(model, base_frame_, imu_frame_);
    Settings settings;
    settings.engage_force = declare_parameter("engage_force", settings.engage_force);
    settings.release_force = declare_parameter("release_force", settings.release_force);
    settings.settle_time = declare_parameter("settle_time", settings.settle_time);
    settings.contact_gap = declare_parameter("contact_gap", settings.contact_gap);
    settings.huber_delta = declare_parameter("huber_delta", settings.huber_delta);
    settings.force_saturation = declare_parameter("force_saturation", settings.force_saturation);
    settings.confidence_time = declare_parameter("confidence_time", settings.confidence_time);
    settings.force_rate_limit = declare_parameter("force_rate_limit", settings.force_rate_limit);
    estimator_ = std::make_unique<Estimator>(Go2Kinematics(model, base_frame_), settings);
    integrator_ = std::make_unique<SegmentIntegrator>(declare_parameter("integration_gap", .025));

    K4Settings k4;
    k4.age_min = declare_parameter("k4_age_min", k4.age_min);
    k4.speed_jump = declare_parameter("k4_speed_jump", k4.speed_jump);
    k4.stale_window = declare_parameter("k4_stale_window", k4.stale_window);
    gyro_sigma_ = declare_parameter("gyro_sigma", gyro_sigma_);
    warmup_frames_ = static_cast<int>(declare_parameter("warmup_frames", 20));
    input_timeout_ = declare_parameter("input_timeout", 0.2);
    if (warmup_frames_ < 0 || !(input_timeout_ > 0. && input_timeout_ <= 2.)) {
      throw std::invalid_argument("Invalid warmup_frames or input_timeout");
    }
    k4.validate();
    gate_ = std::make_unique<SingleSupportGate>(k4);
    bias_ = BiasModel::week6();
    const auto scale = declare_parameter("bias_scale", std::vector<double>{
        bias_.scale.x(), bias_.scale.y(), bias_.scale.z()});
    const auto offset = declare_parameter("bias_offset", std::vector<double>{
        bias_.bias.x(), bias_.bias.y(), bias_.bias.z()});
    if (scale.size() != 3 || offset.size() != 3) {
      throw std::invalid_argument("bias_scale and bias_offset require three values");
    }
    bias_.scale = Eigen::Map<const Eigen::Vector3d>(scale.data());
    bias_.bias = Eigen::Map<const Eigen::Vector3d>(offset.data());
    bias_.validate();
    // Week 9 ablation needs K3 and K3-Bias as separate variants; the bias model
    // is therefore independent of the K4 method selection.
    bias_enabled_ = declare_parameter("velocity_bias_enabled", true);
    r3_.s_prop = declare_parameter("r3_s_prop", r3_.s_prop);
    r3_.k_base = declare_parameter("r3_k_base", r3_.k_base);
    r3_.k_disagreement = declare_parameter("r3_k_disagreement", r3_.k_disagreement);
    r3_.k_impact = declare_parameter("r3_k_impact", r3_.k_impact);
    r3_.k_single = declare_parameter("r3_k_single", r3_.k_single);
    r3_.var_min = declare_parameter("r3_var_min", r3_.var_min);
    r3_.var_max = declare_parameter("r3_var_max", r3_.var_max);
    r3_.validate();
    r3_model_ = declare_parameter("r3.contact_model", std::string("legacy"));
    if (r3_model_ != "legacy" && r3_model_ != "r3_new" && r3_model_ != "support_conditioned")
      throw std::invalid_argument("Unknown R3 covariance model");
    const auto beta = declare_parameter("r3.contact_beta", std::vector<double>{.00001,0.,0.,0.});
    if (beta.size() != 4)
      throw std::invalid_argument("R3 requires four contact coefficients");
    r3_contact_beta_ = Eigen::Map<const Eigen::Vector4d>(beta.data());
    contact_variance(r3_contact_beta_, 0., 0., false);
    const auto shift = declare_parameter("r3.output_translation", std::vector<double>{});
    const auto rotation = declare_parameter("r3.output_rotation", std::vector<double>{});
    base_from_r3_output_ = base_from_imu_;
    if (!shift.empty() || !rotation.empty()) {
      if (shift.size()!=3 || rotation.size()!=9)
        throw std::invalid_argument("Output transform requires translation and row-major rotation");
      base_from_r3_output_.translation() = Eigen::Map<const Eigen::Vector3d>(shift.data());
      base_from_r3_output_.linear() =
          Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(rotation.data());
      const Eigen::Matrix3d r=base_from_r3_output_.linear();
      if (!base_from_r3_output_.matrix().allFinite() || r.determinant()<=0. ||
          !(r.transpose()*r).isApprox(Eigen::Matrix3d::Identity(),1e-6))
        throw std::invalid_argument("Invalid R3 output transform");
    }

    body_velocity_ = create_publisher<geometry_msgs::msg::TwistStamped>("~/velocity", 20);
    imu_velocity_ = create_publisher<geometry_msgs::msg::TwistStamped>("~/velocity_imu", 20);
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("~/odom", 20);
    state_ = create_publisher<msg::LegState>("~/state", 20);
    diagnostics_ = create_publisher<msg::LegDiagnostics>("~/diagnostics", 20);
    leg_velocity_ = create_publisher<msg::LegVelocity>("~/observation", 20);
    const auto qos = rclcpp::SensorDataQoS().keep_last(128);
    if (mode_ == "lowstate") {
      const auto topic = declare_parameter("lowstate_topic", std::string("/lowstate"));
      lowstate_ = create_subscription<unitree_go::msg::LowState>(
          topic, qos, [this](unitree_go::msg::LowState::ConstSharedPtr m) { on_lowstate(*m); });
    } else if (mode_ == "gazebo") {
      start_simulation(qos);
    } else {
      throw std::invalid_argument("input must be lowstate or gazebo");
    }
  }

  bool replay_requested() const { return !replay_input_.empty(); }

  void run_replay() {
    if (mode_ != "gazebo" || replay_output_.empty())
      throw std::invalid_argument("Leg replay requires Gazebo input and research.output");
    const std::filesystem::path directory(replay_output_);
    std::filesystem::create_directories(directory);
    std::ifstream source(replay_input_, std::ios::binary);
    replay_cdr_.open(directory / "observations.bin", std::ios::binary);
    replay_csv_.open(directory / "legs.csv");
    if (!source || !replay_cdr_ || !replay_csv_) throw std::runtime_error("Unable to open leg replay files");
    replay_csv_ << std::setprecision(17)
                << "ns,valid,reason,support,n_eff,sigma,k3x,k3y,k3z,k4x,k4y,k4z,wx,wy,wz,imu_age\n";
    features_.open(directory / "contact_features.csv");
    if (!features_) throw std::runtime_error("Unable to open R3 feature data");
    features_ << std::setprecision(17)
              << "ns,ready,valid,reason,support,n_eff,single,dv,impact,legacy_variance,contact_var,"
                 "k3_raw_x,k3_raw_y,k3_raw_z,k3_bias_x,k3_bias_y,k3_bias_z,k4_x,k4_y,k4_z,"
                 "omega_x,omega_y,omega_z,acc_x,acc_y,acc_z";
    for (const auto *leg : kLegNames) {
      for (const auto *name : {"force","force_rate","contact_age","weight","res_x","res_y","res_z"})
        features_ << ',' << leg << '_' << name;
    }
    for (const auto *name : {"prop","published"})
      for (int i=0;i<3;++i) for (int j=0;j<3;++j) features_ << ',' << name << i << j;
    features_ << '\n';
    int64_t previous_stamp = -1;
    int64_t stamp;
    while (source.read(reinterpret_cast<char *>(&stamp), sizeof(stamp))) {
      uint8_t type;
      uint32_t length;
      if (!source.read(reinterpret_cast<char *>(&type), sizeof(type)) ||
          !source.read(reinterpret_cast<char *>(&length), sizeof(length)) ||
          length == 0 || length > 65536 || stamp < previous_stamp)
        throw std::runtime_error("Invalid leg replay record");
      previous_stamp = stamp;
      replay_now_ = SteadyClock::time_point(std::chrono::nanoseconds(stamp));
      rclcpp::SerializedMessage cdr(length);
      auto &data = cdr.get_rcl_serialized_message();
      if (!source.read(reinterpret_cast<char *>(data.buffer), length))
        throw std::runtime_error("Truncated leg replay message");
      data.buffer_length = length;
      if (type == 0) on_sim_imu(decode<sensor_msgs::msg::Imu>(cdr));
      else if (type <= kLegCount) on_force(type - 1, decode<geometry_msgs::msg::WrenchStamped>(cdr));
      else if (type == kLegCount + 1) on_joints(decode<sensor_msgs::msg::JointState>(cdr));
      else throw std::runtime_error("Unknown leg replay message type");
    }
    if (!source.eof() || source.gcount() != 0) throw std::runtime_error("Truncated leg replay stamp");
    if (!replay_now_) throw std::runtime_error("Empty leg replay file");
    *replay_now_ += std::chrono::milliseconds(121);
    finish_gazebo_frames();
    if (!last_processed_) throw std::runtime_error("No leg replay frames produced");
  }

private:
  SteadyClock::time_point input_clock() const {
    return replay_now_ ? *replay_now_ : SteadyClock::now();
  }

  template<class Message>
  static Message decode(rclcpp::SerializedMessage &cdr) {
    Message message;
    rclcpp::Serialization<Message>().deserialize_message(&cdr, &message);
    return message;
  }

  void start_simulation(const rclcpp::QoS &qos) {
    const auto joint_topic = declare_parameter("joint_topic", std::string("/sim/joint_states"));
    const auto imu_topic = declare_parameter("imu_topic", std::string("/sim/body_imu"));
    const auto force_prefix = declare_parameter("force_prefix", std::string("/sim/foot_force/"));
    imu_max_age_ = declare_parameter("imu_max_age", .0061);
    const double history = declare_parameter("imu_history", .03);
    if (!(imu_max_age_ > 0. && imu_max_age_ <= .10 && history >= imu_max_age_ && history <= .5)) {
      throw std::invalid_argument("Invalid Gazebo IMU age or history");
    }
    imu_history_ = static_cast<int64_t>(std::llround(history * 1e9));
    if (replay_requested()) return;
    joints_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        joint_topic, qos, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_joints(*m); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_sim_imu(*m); });
    for (size_t i = 0; i < kLegCount; ++i) {
      forces_sub_[i] = create_subscription<geometry_msgs::msg::WrenchStamped>(
          force_prefix + kLegNames[i], qos,
          [this, i](geometry_msgs::msg::WrenchStamped::ConstSharedPtr m) { on_force(i, *m); });
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] { finish_gazebo_frames(); });
  }

  void on_sim_imu(const sensor_msgs::msg::Imu &m) {
    if (m.header.frame_id != imu_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Ignoring IMU with frame '%s'; expected '%s'", m.header.frame_id.c_str(), imu_frame_.c_str());
      return;
    }
    const auto &w = m.angular_velocity;
    const auto &r = m.orientation;
    const Eigen::Quaterniond attitude = m.orientation_covariance[0] < 0.
        ? Eigen::Quaterniond(kNaN, 0., 0., 0.) : Eigen::Quaterniond(r.w, r.x, r.y, r.z);
    const auto &a = m.linear_acceleration;
    imus_.try_emplace(nanoseconds(m.header.stamp),
        Imu{Eigen::Vector3d(w.x, w.y, w.z), attitude, Eigen::Vector3d(a.x,a.y,a.z)});
    imu_seen_ = true;
    trim(imus_);
    finish_gazebo_frames();
  }

  void on_force(size_t i, const geometry_msgs::msg::WrenchStamped &m) {
    forces_[i].try_emplace(nanoseconds(m.header.stamp), m.wrench.force.z);
    force_seen_[i] = true;
    trim(forces_[i]);
    finish_gazebo_frames();
  }

  template<class T>
  static void trim(std::map<int64_t, T> &sample) {
    while (sample.size() > 400) {
      sample.erase(sample.begin());
    }
  }

  void on_joints(const sensor_msgs::msg::JointState &m) {
    const auto ns = nanoseconds(m.header.stamp);
    if (latest_joint_ && ns + 500'000'000 < *latest_joint_) {
      // Simulator time reset. Pending data belonged to the old time epoch.
      latest_joint_.reset();
      last_processed_.reset();
      joints_.clear();
      imus_.clear();
      for (auto &f : forces_) {
        f.clear();
      }
      estimator_->reset();
      if (gate_) gate_->reset();
      integrator_->invalidate();
      reset_readiness();
    }
    if (last_processed_ && ns <= *last_processed_) {
      return;
    }
    if (m.name.size() != m.position.size() || m.name.size() != m.velocity.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                          "JointState must contain position and velocity by joint name");
      return;
    }
    JointSample sample;
    for (size_t i = 0; i < kJointCount; ++i) {
      const auto name = std::find(m.name.begin(), m.name.end(), Go2Kinematics::joint_names()[i]);
      if (name == m.name.end()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                            "JointState is missing %s", Go2Kinematics::joint_names()[i].c_str());
        return;
      }
      const auto j = std::distance(m.name.begin(), name);
      sample.q[i] = m.position[j];
      sample.dq[i] = m.velocity[j];
    }
    sample.arrival = input_clock();
    joints_.try_emplace(ns, sample);
    joint_seen_ = true;
    last_joint_arrival_ = input_clock();
    latest_joint_ = std::max(latest_joint_.value_or(ns), ns);
    finish_gazebo_frames();
  }

  void finish_gazebo_frames() {
    while (!joints_.empty()) {
      const auto entry = joints_.begin();
      const auto ns = entry->first;
      Force force;
      bool force_watermarks = true;
      for (size_t i = 0; i < kLegCount; ++i) {
        const auto datum = forces_[i].find(ns);
        force_watermarks &= !forces_[i].empty() && forces_[i].rbegin()->first >= ns;
        force[i] = datum == forces_[i].end() ? kNaN : datum->second;
      }
      const bool imu_watermark = !imus_.empty() && imus_.rbegin()->first >= ns;
      // A newer joint sample can arrive before another sensor's queued callbacks.
      // Wait for each input stream to reach this timestamp or for bounded wall time.
      const bool expired = input_clock() - entry->second.arrival > std::chrono::milliseconds(120);
      if ((!force_watermarks || !imu_watermark) && !expired) {
        break;
      }
      Imu imu;
      double age = kNaN;
      const auto after = imus_.upper_bound(ns);
      if (after != imus_.begin()) {
        const auto sample = std::prev(after);
        age = (ns - sample->first) * 1e-9;
        if (age <= imu_max_age_ + 1e-12) {
          imu = sample->second;
        }
      }
      emit(ns, entry->second, imu, force, age);
      last_processed_ = ns;
      joints_.erase(entry);
      erase_before(imus_, ns - imu_history_);
      for (auto &channel : forces_) {
        erase_before(channel, ns);
      }
    }
  }

  void on_lowstate(const unitree_go::msg::LowState &m) {
    const auto received = SteadyClock::now();
    const uint32_t step = m.tick - previous_tick_;
    if (last_lowstate_) {
      if (step == 0) {
        return;
      }
      if (step > 0x7fffffffU) {
        if (received - *last_lowstate_ < std::chrono::seconds(1)) {
          return;  // Discard late samples in the current epoch.
        }
        last_lowstate_.reset();
        estimator_->reset();
        if (gate_) gate_->reset();
      if (gate_) gate_->reset();
        integrator_->invalidate();
      }
    }
    if (!last_lowstate_) {
      hardware_stamp_ = std::max(now().nanoseconds(), hardware_stamp_ + 1);
    } else {
      hardware_stamp_ += int64_t{step} * 1'000'000;
    }
    previous_tick_ = m.tick;
    last_lowstate_ = received;
    JointSample sample;
    Force force;
    for (size_t i = 0; i < kJointCount; ++i) {
      sample.q[i] = m.motor_state[i].q;
      sample.dq[i] = m.motor_state[i].dq;
    }
    for (size_t i = 0; i < kLegCount; ++i) {
      force[i] = m.foot_force[i];
    }
    const auto &w = m.imu_state.gyroscope;
    const auto &r = m.imu_state.quaternion;
    emit(hardware_stamp_, sample,
         Imu{Eigen::Vector3d(w[0], w[1], w[2]), Eigen::Quaterniond(r[0], r[1], r[2], r[3])},
         force, 0.);
  }

  /// Layer 1 of the readiness logic: are the required streams present and fresh?
  /// Contact state is deliberately not part of this test - legs lift and land all
  /// the time during normal walking and that must not re-initialise the node.
  void reset_readiness() {
    ready_ = false;
    ready_frames_ = 0;
    warmup_stamp_ = 0;
    joint_seen_ = false;
    imu_seen_ = false;
    force_seen_.fill(false);
  }

  bool inputs_valid() const {
    if (!joint_seen_ || !imu_seen_) return false;
    if (!std::all_of(force_seen_.begin(), force_seen_.end(), [](bool v) { return v; })) return false;
    const auto stale = std::chrono::duration<double>(input_clock() - last_joint_arrival_);
    return stale.count() <= input_timeout_;
  }

  /// Layer 2 of the readiness logic: warm-up counts *distinct* joint stamps only,
  /// so re-processing one cached sample can never satisfy the counter.
  bool warmup_step(int64_t ns) {
    if (ns == warmup_stamp_) return false;
    warmup_stamp_ = ns;
    return ++ready_frames_ >= warmup_frames_;
  }

  /// Layer 3: is there a settled, reliable support leg for this observation?
  static bool has_reliable_support(const Observation &result) {
    if (result.support_count <= 0) return false;
    double settled = -1.0;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (result.support[i] && std::isfinite(result.contact_age[i])) {
        settled = std::max(settled, result.contact_age[i]);
      }
    }
    return settled > 0.0;
  }

  void emit(int64_t ns, const JointSample &sample, const Imu &imu,
            const Force &force, double imu_age) {
    // The joint callback and the Gazebo IMU multiplexer can both deliver the same
    // joint sample; processing it twice would double-step the contact estimator.
    if (ns == last_emit_ns_) return;
    last_emit_ns_ = ns;
    const Eigen::Vector3d omega = base_from_imu_.linear() * (imu.gyro - gyro_bias_);
    const auto result = estimator_->step(ns, sample.q, sample.dq, omega, force);
    if (!inputs_valid()) {
      reset_readiness();
    } else if (!ready_ && warmup_step(ns)) {
      ready_ = true;
    }
    const double t = ns * 1e-9;
    const bool k3_finite = result.velocity[3].allFinite();
    const K4Decision decision = gate_->update(t, result.velocity[3], k3_finite, result.support,
                                             result.state, result.contact_age);
    double weight_sum = 0., weight_sq = 0.;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (result.support[i]) {
        weight_sum += result.confidence[i];
        weight_sq += result.confidence[i] * result.confidence[i];
      }
    }
    const double n_eff = weight_sum > 0. ? weight_sum * weight_sum / std::max(weight_sq, 1e-12) : 0.;
    bool finite_contact = true;
    double impact = 0.;
    for (size_t i = 0; i < kLegCount; ++i) {
      if (result.support[i]) {
        finite_contact &= std::isfinite(force[i]) && std::isfinite(result.force_rate[i]);
        impact = std::max(impact, std::abs(result.force_rate[i]));
      }
    }
    impact /= 1000.;
    const bool k4_mode = method_ == 4;
    const bool adaptive_requested = k4_mode && r3_model_ != "legacy";
    const bool feature_ok = finite_contact &&
        (result.support_count == 1 || r3_model_ == "support_conditioned" ||
         std::isfinite(result.disagreement));
    const bool estimated_ok = k4_mode ? decision.valid : result.velocity[method_].allFinite();
    const bool support_ok = has_reliable_support(result);
    const bool valid = ready_ && support_ok && estimated_ok && (!adaptive_requested || feature_ok);
    Eigen::Vector3d estimate = Eigen::Vector3d::Constant(kNaN);
    if (valid) {
      estimate = k4_mode ? bias_.apply(result.velocity[3])
                         : (bias_enabled_ ? bias_.apply(result.velocity[method_])
                                          : result.velocity[method_]);
    }
    const double variance = k4_mode
        ? r3_variance(r3_, result.disagreement, impact, decision.single)
        : FixedCovariance::kR0Sigma * FixedCovariance::kR0Sigma;
    const double sigma = std::sqrt(variance);
    const Eigen::Quaterniond world_from_base =
        imu.attitude * Eigen::Quaterniond(base_from_imu_.linear().transpose());
    const auto position = valid ? integrator_->step(ns, estimate, world_from_base) : std::nullopt;

    msg::LegState state;
    state.header.stamp = rclcpp::Time(ns);
    state.header.frame_id = base_frame_;
    state.vertical_force = force;
    state.support = result.support;
    state.contact_age = result.contact_age;
    state.contact_confidence = result.confidence;
    state.robust_weight = result.final_weight;
    state.support_count = static_cast<uint8_t>(result.support_count);
    state.multi_leg_rms = result.multileg_rms;
    state.imu_age = imu_age;
    state.velocity_valid = valid;
    state.odometry_segment = position ? position->segment : 0;
    for (size_t i = 0; i < kLegCount; ++i) {
      assign_xyz(state.foot_position[i], result.foot_position[i]);
      assign_xyz(state.foot_relative_velocity[i], result.foot_velocity[i]);
      assign_xyz(state.leg_body_velocity[i], result.candidate[i]);
      assign_xyz(state.estimates[i], result.velocity[i]);
    }
    state_->publish(state);

    msg::LegDiagnostics diag;
    diag.header = state.header;
    diag.valid = valid;
    diag.reason = !ready_ ? static_cast<uint8_t>(RejectReason::kNotInitialized)
        : !support_ok ? static_cast<uint8_t>(RejectReason::kContactUnstable)
           : (adaptive_requested && !feature_ok) ? static_cast<uint8_t>(RejectReason::kNotFinite)
                 : (k4_mode ? static_cast<uint8_t>(decision.reason)
                            : (estimated_ok ? 0 : static_cast<uint8_t>(RejectReason::kNotFinite)));
    diag.support_count = static_cast<uint8_t>(result.support_count);
    diag.n_eff = n_eff;
    diag.sigma = sigma;
    diag.single_support = decision.single;
    diag.single_age = decision.single_age;
    diag.reference_age = decision.reference_age;
    diag.jump = decision.jump;
    diag.disagreement = std::isfinite(result.disagreement) ? result.disagreement : -1.;
    diag.impact = impact;
    diagnostics_->publish(diag);

    // Unified observation for FAST-LIO2: velocity at the IMU origin in the IMU
    // frame together with its covariance. Invalid samples are published too so
    // that the shadow mode can log why a scan had no measurement.
    msg::LegVelocity observation;
    observation.header = state.header;
    observation.header.frame_id = imu_output_frame_;
    observation.method = static_cast<uint8_t>(method_);
    observation.valid = valid;
    observation.reject_reason = diag.reason;
    observation.support_count = static_cast<int32_t>(result.support_count);
    observation.effective_support = n_eff;
    observation.confidence = result.support_count > 0
        ? weight_sum / static_cast<double>(result.support_count) : 0.;
    observation.sigma = sigma;
    Eigen::Matrix3d propagation = Eigen::Matrix3d::Constant(kNaN);
    double contact = kNaN;
    if ((replay_now_ && result.support_count > 0 && k3_finite && feature_ok) ||
        (valid && r3_model_ != "legacy")) {
      const Eigen::Matrix3d bias_jacobian = bias_.scale.cwiseInverse().asDiagonal();
      propagation = estimator_->propagated_covariance(result, sample.q, sample.dq, omega,
          bias_jacobian, base_from_r3_output_, gyro_sigma_);
      contact = contact_variance(r3_contact_beta_,
          r3_model_ == "support_conditioned" ? 0. : result.disagreement,
          r3_model_ == "support_conditioned" ? 0. : impact, result.support_count == 1);
    }
    if (valid) {
      const auto imu_velocity = transform_to_imu(
          estimate, variance * Eigen::Matrix3d::Identity(), omega,
          std::pow(gyro_sigma_, 2) * Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero(),
          base_from_imu_);
      const bool adaptive = k4_mode && r3_model_ != "legacy";
      if (adaptive) {
        assign_xyz(observation.velocity, velocity_at_imu(estimate, omega, base_from_r3_output_));
        observation.sigma = std::sqrt(propagation.trace()/3. + contact);
      } else assign_xyz(observation.velocity, imu_velocity.velocity_imu);
      for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) {
          observation.covariance[r * 3 + c] = adaptive ?
              propagation(r,c) + (r==c ? contact : 0.) : imu_velocity.covariance(r,c);
        }
      }
    }
    if (replay_now_) {
      rclcpp::SerializedMessage cdr;
      rclcpp::Serialization<msg::LegVelocity>().serialize_message(&observation, &cdr);
      const auto &data = cdr.get_rcl_serialized_message();
      const uint32_t length = data.buffer_length;
      replay_cdr_.write(reinterpret_cast<const char *>(&length), sizeof(length));
      replay_cdr_.write(reinterpret_cast<const char *>(data.buffer), length);
      replay_csv_ << ns << ',' << valid << ',' << static_cast<unsigned>(diag.reason)
                  << ',' << result.support_count << ',' << n_eff << ',' << sigma;
      const Eigen::Vector3d k3 = bias_.apply(result.velocity[3]);
      const std::array<const Eigen::Vector3d *, 3> logged_velocities{&k3, &estimate, &omega};
      for (const auto *v : logged_velocities)
        for (int axis = 0; axis < 3; ++axis) replay_csv_ << ',' << (*v)[axis];
      replay_csv_ << ',' << imu_age << '\n';
      features_ << ns << ',' << ready_ << ',' << valid << ',' << static_cast<unsigned>(diag.reason)
                << ',' << result.support_count << ',' << n_eff << ',' << decision.single
                << ',' << (result.support_count > 1 ? result.disagreement : kNaN)
                << ',' << impact << ',' << variance << ',' << contact;
      const auto vector = [&](const Eigen::Vector3d &value) {
        for (int axis=0;axis<3;++axis) features_ << ',' << value[axis];
      };
      vector(result.velocity[3]);
      vector(k3);
      vector(estimate);
      vector(omega);
      vector(base_from_imu_.linear()*imu.acceleration);
      for (size_t i=0;i<kLegCount;++i) {
        features_ << ',' << force[i] << ',' << result.force_rate[i] << ',' << result.contact_age[i]
                  << ',' << result.final_weight[i];
        vector(result.candidate[i]-result.velocity[3]);
      }
      for (int i=0;i<3;++i) for (int j=0;j<3;++j) features_ << ',' << propagation(i,j);
      for (const double value : observation.covariance) features_ << ',' << value;
      features_ << '\n';
    }
    leg_velocity_->publish(observation);
    if (!valid) {
      return;
    }
    geometry_msgs::msg::TwistStamped twist;
    twist.header = state.header;
    assign_xyz(twist.twist.linear, estimate);
    assign_xyz(twist.twist.angular, omega);
    body_velocity_->publish(twist);
    if (position) {
      nav_msgs::msg::Odometry odom;
      odom.header.stamp = twist.header.stamp;
      odom.header.frame_id = odom_frame_ + "_" + std::to_string(position->segment);
      odom.child_frame_id = base_frame_;
      assign_xyz(odom.pose.pose.position, position->position);
      assign_xyz(odom.pose.pose.orientation, position->orientation.vec());
      odom.pose.pose.orientation.w = position->orientation.w();
      odom.twist.twist = twist.twist;
      // Pose is a dead-reckoned integral: keep it uninformative. The twist
      // covariance carries the calibrated observation variance (R0 or R3).
      for (size_t i = 0; i < 6; ++i) {
        odom.pose.covariance[7 * i] = 1e6;
        odom.twist.covariance[7 * i] = 0.;
      }
      for (size_t i = 0; i < 3; ++i) {
        odom.twist.covariance[7 * i] = variance;
      }
      odom.twist.covariance[7 * 3] = 1e6;
      odom.twist.covariance[7 * 4] = 1e6;
      odom.twist.covariance[7 * 5] = 1e6;
      odometry_->publish(odom);
    }
    twist.header.frame_id = imu_output_frame_;
    assign_xyz(twist.twist.linear, velocity_at_imu(estimate, omega, base_from_imu_));
    assign_xyz(twist.twist.angular, base_from_imu_.linear().transpose() * omega);
    imu_velocity_->publish(twist);
  }

  std::string replay_input_, replay_output_;
  std::optional<SteadyClock::time_point> replay_now_;
  std::ofstream replay_cdr_, replay_csv_;
  std::ofstream features_;
  std::string r3_model_;
  Eigen::Vector4d r3_contact_beta_;
  Eigen::Isometry3d base_from_r3_output_;
  std::string mode_, base_frame_, imu_frame_, imu_output_frame_, odom_frame_;
  int method_;
  double imu_max_age_ = .0061;
  int64_t imu_history_ = 30'000'000;
  Eigen::Vector3d gyro_bias_;
  Eigen::Isometry3d base_from_imu_;
  std::unique_ptr<Estimator> estimator_;
  std::unique_ptr<SegmentIntegrator> integrator_;
  std::unique_ptr<SingleSupportGate> gate_;
  BiasModel bias_;
    bool bias_enabled_ = true;
  R3Params r3_;
  std::optional<int64_t> latest_joint_, last_processed_;
  std::map<int64_t, JointSample> joints_;
  std::map<int64_t, Imu> imus_;
  std::array<std::map<int64_t, double>, kLegCount> forces_;
  std::optional<SteadyClock::time_point> last_lowstate_;
  uint32_t previous_tick_ = 0;
  int64_t hardware_stamp_ = 0;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr body_velocity_, imu_velocity_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<msg::LegState>::SharedPtr state_;
  rclcpp::Publisher<msg::LegDiagnostics>::SharedPtr diagnostics_;
  rclcpp::Publisher<msg::LegVelocity>::SharedPtr leg_velocity_;
  double gyro_sigma_{0.002};  ///< Nominal gyro noise, rad/s, for the lever-arm term
  int warmup_frames_{20};     ///< frames of ready inputs before publishing
  double input_timeout_{0.2};  ///< s without joint data before the node drops READY
  bool ready_{false};
  int ready_frames_{0};
  int64_t warmup_stamp_{0};
  int64_t last_emit_ns_{0};
  bool joint_seen_{false};
  bool imu_seen_{false};
  std::array<bool, kLegCount> force_seen_{};
  SteadyClock::time_point last_joint_arrival_{};
  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr lowstate_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::array<rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr, kLegCount> forces_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2_leg_odometry

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<go2_leg_odometry::LegOdometryNode>();
    if (node->replay_requested()) node->run_replay();
    else rclcpp::spin(node);
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
