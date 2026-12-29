// -*- coding: utf-8 -*-
//
// lowstate_to_imu: 把 Go2 机身 IMU（/lowstate, unitree_go/LowState, ~500 Hz）
// 转成标准 sensor_msgs/Imu 发布到 /go2/imu，供 FAST-LIVO2 使用。
//
// 这是 scripts/lowstate_to_imu.py 的 C++ 版本，逻辑与 Python 版保持一致：
//   * /lowstate 没有 header/stamp，但有毫秒级 MCU tick（uint32，每 2 ms +2），
//     时间戳 = tick * 0.001 + C，C 是"机器人 MCU 时钟 ↔ 雷达时钟"的偏差。
//   * C 用 /utlidar/imu 的 header.stamp 与"当前最新 LowState tick"配对做在线估计：
//     最近 window_sec 秒候选的 p01（低分位数）作为目标值（DDS 迟滞只会让候选偏大），
//     10 Hz 限速平滑（≤0.2 ms/次），并锁在标定值 ±10 ms 内（C 只会随晶振慢漂）。
//   * 标定完成前 LowState 先缓存（最多 20000 帧 ≈40 s），标定后按顺序补发。
//   * 输出 stamp 严格单调递增（FAST-LIVO2 收到回退时间戳会丢样本）。
//
// 为什么用 C++：Python 桥接在整机流水线下只能消费 ~300 Hz（低于 /lowstate 的
// ~500 Hz），rclpy 单线程 + GIL + LowState 大消息的 Python 对象化导致 3~4 s 的
// 排队延迟；C++ 版没有这些开销，可稳定跟满 500 Hz。
//
// 参数：
//   input_topic    默认 /lowstate     机身 IMU 来源（unitree_go/LowState）
//   sync_topic     默认 /utlidar/imu  雷达时钟参考（与雷达同源 header.stamp）
//   out_topic      默认 /go2/imu      输出话题（需与 yaml 里 common.imu_topic 一致）
//   frame_id       默认 body          输出 Imu 的 frame_id
//   window_sec     默认 10.0          计算 C 的滑动窗口长度（秒）
//   calib_sec      默认 2.0           标定开始前至少积累多少秒的配对样本
//   calib_samples  默认 200           标定完成所需的最少配对数
//   decimate       默认 1             每 N 帧发布 1 帧（1=全速 500 Hz；2=250 Hz）

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "unitree_go/msg/low_state.hpp"

namespace {
constexpr const char *kNodeName = "lowstate_to_imu";
constexpr int64_t kTickWrap = int64_t{1} << 32;
constexpr double kClampRange = 0.010;            // C 锁在标定值 ±10 ms 内
constexpr double kSmoothStep = 0.0002;           // 每次最多修正 0.2 ms
constexpr size_t kPendingMax = 20000;            // ≈40 s @500 Hz
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

class LowStateToImuCpp : public rclcpp::Node {
 public:
  LowStateToImuCpp() : rclcpp::Node(kNodeName) {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/lowstate");
    sync_topic_ = this->declare_parameter<std::string>("sync_topic", "/utlidar/imu");
    out_topic_ = this->declare_parameter<std::string>("out_topic", "/go2/imu");
    frame_id_ = this->declare_parameter<std::string>("frame_id", "body");
    const auto joint_topic = this->declare_parameter<std::string>("joint_states_topic", "");
    window_sec_ = this->declare_parameter<double>("window_sec", 10.0);
    calib_sec_ = this->declare_parameter<double>("calib_sec", 2.0);
    calib_samples_ = this->declare_parameter<int>("calib_samples", 200);
    const int decimate_param = this->declare_parameter<int>("decimate", 1);
    decimate_ = (decimate_param > 1) ? decimate_param : 1;

    // 订阅用 BEST_EFFORT（与机身 /lowstate、/utlidar/imu 发布端兼容）；
    // 深度取 200（≈0.4 s @500 Hz），避免像 Python 版那样堆出 4 s 积压。
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(200)).best_effort();
    // FAST-LIVO2 的 IMU 订阅是 BEST_EFFORT，这里仍用 RELIABLE 以兼容两类订阅者。
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(2000)).reliable();

    pub_ = this->create_publisher<sensor_msgs::msg::Imu>(out_topic_, pub_qos);
    if (!joint_topic.empty()) {
      joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(joint_topic, 150);
    }
    sub_lowstate_ = this->create_subscription<unitree_go::msg::LowState>(
        input_topic_, sub_qos,
        std::bind(&LowStateToImuCpp::onLowState, this, std::placeholders::_1));
    sub_sync_ = this->create_subscription<sensor_msgs::msg::Imu>(
        sync_topic_, sub_qos,
        std::bind(&LowStateToImuCpp::onSync, this, std::placeholders::_1));
    timer_offset_ = this->create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&LowStateToImuCpp::refreshOffset, this));
    timer_report_ = this->create_wall_timer(
        std::chrono::seconds(5), std::bind(&LowStateToImuCpp::report, this));

    RCLCPP_INFO(this->get_logger(),
                "lowstate_to_imu(C++): %s -> %s，时间基准取自 %s"
                "（%.1f s 窗口 p01 估计 + 限速平滑），decimate=%d",
                input_topic_.c_str(), out_topic_.c_str(), sync_topic_.c_str(),
                window_sec_, decimate_);
  }

 private:
  // ------------------------------------------------------------- callbacks
  /** 记录一对 (当前最新 LowState tick, 雷达时间戳) → 候选偏移 C。 */
  void onSync(const sensor_msgs::msg::Imu::SharedPtr m) {
    if (last_tick_ < 0) {
      return;
    }
    ++n_sync_;
    const double s = static_cast<double>(m->header.stamp.sec) +
                     static_cast<double>(m->header.stamp.nanosec) * 1e-9;
    const double wall = nowSec();
    if (!first_pair_wall_valid_) {
      first_pair_wall_ = wall;
      first_pair_wall_valid_ = true;
    }
    candidates_.emplace_back(wall, s - static_cast<double>(last_tick_) * 0.001);
  }

  void onLowState(const unitree_go::msg::LowState::SharedPtr m) {
    ++n_lowstate_;
    const int64_t tick = m->tick;
    if (last_tick_ >= 0 && tick - last_raw_tick_ < -kTickWrap / 2) {
      tick_epoch_ += kTickWrap;
    }
    const int64_t extended_tick = tick_epoch_ + tick;
    if (extended_tick <= last_tick_ ||
        (last_tick_ >= 0 && extended_tick - last_tick_ > kTickWrap / 2)) {
      ++n_tick_skip_;
      return;
    }
    last_raw_tick_ = tick;
    last_tick_ = extended_tick;

    if (!c_offset_valid_) {
      if (pending_.size() >= kPendingMax)
        pending_.pop_front();
      pending_.emplace_back(m, extended_tick);
      return;
    }
    if (decimate_ > 1 && (n_lowstate_ % static_cast<int64_t>(decimate_)) != 0) {
      return;
    }
    publishOne(*m, extended_tick);
  }

  // --------------------------------------------------------------- helpers
  static double nowSec() {
    using clock = std::chrono::steady_clock;
    static const clock::time_point t0 = clock::now();
    return std::chrono::duration<double>(clock::now() - t0).count();
  }

  /** 用低分位数（p01）估计 C —— DDS 迟滞只让 C_i 偏大，p01 最接近真值。 */
  double estimateTarget(double now) {
    while (!candidates_.empty() && (now - candidates_.front().first) > window_sec_) {
      candidates_.pop_front();
    }
    std::vector<double> vals;
    vals.reserve(candidates_.size());
    for (const auto &c : candidates_) {
      vals.push_back(c.second);
    }
    const int n = static_cast<int>(vals.size());
    if (n < calib_samples_) {
      return kNaN;
    }
    std::sort(vals.begin(), vals.end());
    if (n < 20) {
      return vals[0];
    }
    const int k = std::max(1, static_cast<int>(std::lround(0.01 * n)));
    return 0.5 * (vals[k - 1] + vals[k]);
  }

  /** 10 Hz：重新估计 C 并做限速平滑（避免时间轴抖动/回退）。 */
  void refreshOffset() {
    if (candidates_.empty()) {
      return;
    }
    const double now = nowSec();
    const double target = estimateTarget(now);

    if (!c_offset_valid_) {
      const double span = first_pair_wall_valid_ ? (now - first_pair_wall_) : 0.0;
      if (std::isnan(target) || span < calib_sec_) {
        return;
      }
      c_offset_ = target;
      c_calib_ = target;
      c_offset_valid_ = true;
      c_calib_valid_ = true;
      RCLCPP_INFO(this->get_logger(),
                  "时钟标定完成: C=%.6f s (%zu 对样本, 跨度 %.2fs)，补发缓存 %zu 帧",
                  c_offset_, candidates_.size(), span, pending_.size());
      for (const auto &[message, tick] : pending_) {
        publishOne(*message, tick);
      }
      pending_.clear();
      return;
    }

    if (std::isnan(target)) {
      return;
    }
    if (c_calib_valid_ && std::fabs(target - c_calib_) > kClampRange) {
      ++n_clamped_;
      return;
    }
    const double err = target - c_offset_;
    if (err > kSmoothStep) {
      c_offset_ += kSmoothStep;
    } else if (err < -kSmoothStep) {
      c_offset_ -= kSmoothStep;
    } else {
      c_offset_ = target;
    }
  }

  void publishOne(const unitree_go::msg::LowState &m, int64_t tick) {
    double stamp = static_cast<double>(tick) * 0.001 + c_offset_;
    if (last_stamp_valid_ && stamp <= last_stamp_) {
      // 时间轴不允许回退：让这一帧贴着上一帧
      ++n_hold_;
      stamp = last_stamp_ + 0.0002;
    }
    last_stamp_ = stamp;
    last_stamp_valid_ = true;

    sensor_msgs::msg::Imu out;
    const double sec_floor = std::floor(stamp);
    out.header.stamp.sec = static_cast<int32_t>(sec_floor);
    out.header.stamp.nanosec = static_cast<uint32_t>((stamp - sec_floor) * 1e9);
    out.header.frame_id = frame_id_;

    const auto &imu = m.imu_state;
    out.angular_velocity.x = imu.gyroscope[0];
    out.angular_velocity.y = imu.gyroscope[1];
    out.angular_velocity.z = imu.gyroscope[2];
    out.linear_acceleration.x = imu.accelerometer[0];
    out.linear_acceleration.y = imu.accelerometer[1];
    out.linear_acceleration.z = imu.accelerometer[2];
    // Unitree stores the quaternion as [w, x, y, z].
    out.orientation.w = imu.quaternion[0];
    out.orientation.x = imu.quaternion[1];
    out.orientation.y = imu.quaternion[2];
    out.orientation.z = imu.quaternion[3];
    // 协方差保持全零（FAST-LIVO2 不使用 orientation/协方差字段）

    pub_->publish(out);
    ++n_out_;
    if (joint_pub_ && n_out_ % 10 == 0)
      publishJoints(m, out.header.stamp);
  }

  void publishJoints(const unitree_go::msg::LowState &state,
                     const builtin_interfaces::msg::Time &stamp) {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    // Unitree motor indices are FR, FL, RR, RL in groups of three.
    joints.name = {
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    };
    joints.position.reserve(joints.name.size());
    for (size_t index = 0; index < joints.name.size(); ++index)
      joints.position.push_back(state.motor_state[index].q);
    joint_pub_->publish(joints);
  }

  void report() {
    const std::string c = c_offset_valid_ ? std::to_string(c_offset_) : "None";
    std::string win = "n/a";
    if (!candidates_.empty()) {
      win = std::to_string(nowSec() - candidates_.front().first) + "s";
    }
    RCLCPP_INFO(this->get_logger(),
                "lowstate=%ld sync=%ld out=%ld hold=%ld 乱序丢弃=%ld 越界丢弃=%ld "
                "C=%s 候选窗口=%s/%zu",
                static_cast<long>(n_lowstate_), static_cast<long>(n_sync_),
                static_cast<long>(n_out_), static_cast<long>(n_hold_),
                static_cast<long>(n_tick_skip_), static_cast<long>(n_clamped_),
                c.c_str(), win.c_str(), candidates_.size());
  }

  // ---------------------------------------------------------------- params
  std::string input_topic_;
  std::string sync_topic_;
  std::string out_topic_;
  std::string frame_id_;
  double window_sec_{10.0};
  double calib_sec_{2.0};
  int calib_samples_{200};
  int decimate_{1};

  // ------------------------------------------------------------- ros state
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr sub_lowstate_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_sync_;
  rclcpp::TimerBase::SharedPtr timer_offset_;
  rclcpp::TimerBase::SharedPtr timer_report_;

  // -------------------------------------------------------------- data state
  int64_t last_tick_{-1};
  int64_t last_raw_tick_{0};
  int64_t tick_epoch_{0};
  std::deque<std::pair<unitree_go::msg::LowState::SharedPtr, int64_t>> pending_;
  std::deque<std::pair<double, double>> candidates_;  // (wall_time, C_i)

  bool first_pair_wall_valid_{false};
  double first_pair_wall_{0.0};
  bool c_offset_valid_{false};
  bool c_calib_valid_{false};
  double c_offset_{0.0};
  double c_calib_{0.0};
  bool last_stamp_valid_{false};
  double last_stamp_{0.0};

  int64_t n_lowstate_{0};
  int64_t n_sync_{0};
  int64_t n_out_{0};
  int64_t n_tick_skip_{0};
  int64_t n_clamped_{0};
  int64_t n_hold_{0};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LowStateToImuCpp>());
  rclcpp::shutdown();
  return 0;
}
