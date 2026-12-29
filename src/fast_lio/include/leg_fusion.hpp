#pragma once

// Week 9 active mode: apply one reliable leg velocity as a real 23-dof
// measurement update at the end of a LiDAR scan, before the original LiDAR
// iterated update.  The class only prepares the update; the caller commits it
// to the IKFoM filter after all numerical checks passed, so a failed update can
// never leave a partially modified state behind.
//
// evaluate() is a template on the IKFoM state type so that this header does not
// need use-ikfom.hpp (which defines non-inline symbols and would be linked
// twice).  The node instantiates it with `state_ikfom`.

#include <omp.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "go2_leg_odometry/msg/leg_velocity.hpp"
#include "leg_fusion_stability.hpp"
#include "joint_fusion.hpp"
#include <fstream>
#include <iomanip>

namespace go2_leg_odometry_exp {

class LegFusion {
 public:
  struct Config {
    bool enabled{false};
    std::string topic{"/go2_leg_odometry/observation"};
    std::string csv_path;
    double max_time_difference{0.005};
    bool use_k4_gate{true};
    bool reject_stale{true};
    bool subscribe{true};
    std::string frame;
    std::string covariance_mode{"fixed"};
    double fixed_sigma{0.05};
    double measurement_variance_multiplier{1.};
    double adaptive_scale{1.}, sigma_min{.01}, sigma_max{.15};
    int min_support{1};
    double nis_gate{0.0};
    double max_velocity_correction{2.0};
    double max_rotation_correction{0.35};
    // Fault injection: drop every leg observation inside
    // [dropout_start, dropout_start + dropout_duration) of replay time.
    int scan_stride{1};
    int recovery_frames{1};
    double recovery_scale{1.0};
    double huber_threshold{0.0};
    double speed_limit{0.0};
    bool reset_covariance{true};
    std::string reset_components{"all"};
    double dropout_start{-1.0};
    double dropout_duration{0.0};
    research::JointOptions joint;
  };

  template <typename State>
  struct Evaluation {
    std::optional<State> candidate;
    bool applied{false};
    bool matched{false};
    go2_leg_odometry::msg::LegVelocity message;
    research::LegUpdateResult update;
    double time_difference_ms{std::numeric_limits<double>::quiet_NaN()};
    double processing_ms{0.0};
    double reset_norm{0.0};
    double covariance_change{0.0};
    uint64_t scan_id{0};
    uint64_t observation_sequence{0};
    int reject_reason{255};
  };

  LegFusion(rclcpp::Node *node, const Config &config) :
      config_(config), schedule_(config.scan_stride, config.recovery_frames, config.recovery_scale) {
    if (!config_.enabled) return;
    if (config_.scan_stride < 1 || config_.recovery_frames < 1 ||
        !std::isfinite(config_.recovery_scale) || config_.recovery_scale < 1.0 ||
        !std::isfinite(config_.huber_threshold) || config_.huber_threshold < 0.0 ||
        !std::isfinite(config_.speed_limit) || config_.speed_limit < 0.0)
      throw std::invalid_argument("Invalid leg fusion scheduler or robust settings");
    if (!std::isfinite(config_.max_time_difference) || config_.max_time_difference < 0.0)
      throw std::invalid_argument("Invalid leg fusion time window");
    if (!std::isfinite(config_.fixed_sigma) || config_.fixed_sigma <= 0.0 ||
        !std::isfinite(config_.measurement_variance_multiplier) ||
        config_.measurement_variance_multiplier < 1.)
      throw std::invalid_argument("Invalid fixed leg velocity sigma");
    const auto &model = config_.covariance_mode;
    config_.joint.validate();
    if ((config_.joint.mode!="off" || config_.joint.shadow) && config_.nis_gate!=0.)
      throw std::invalid_argument("A fixed NIS gate is disabled for joint fusion");
    adaptive_ = model=="support_conditioned" || model=="r3_old" || model=="r3_new" || model=="anisotropic";
    if (model!="fixed" && model!="message" && !adaptive_)
      throw std::invalid_argument("Invalid leg_fusion.covariance_mode");
    if (!research::boundedObservationCovariance(Eigen::Matrix3d::Identity(),config_.adaptive_scale,
                                               config_.sigma_min,config_.sigma_max))
      throw std::invalid_argument("Invalid dynamic covariance scale or bounds");
    if (config_.reset_components != "all" && config_.reset_components != "so3" &&
        config_.reset_components != "s2")
      throw std::invalid_argument("Invalid covariance reset diagnostic");
    if (!config_.csv_path.empty()) {
      csv_ = std::fopen(config_.csv_path.c_str(), "w");
      if (csv_ != nullptr) {
        std::fprintf(csv_,
                     "t,scan_id,obs_seq,dt_ms,applied,reject,nis,"
                     "zx,zy,zz,hx,hy,hz,nux,nuy,nuz,"
                     "v_before_x,v_before_y,v_before_z,"
                     "v_after_x,v_after_y,v_after_z,"
                     "dp_x,dp_y,dp_z,dtheta_x,dtheta_y,dtheta_z,"
                     "dv_x,dv_y,dv_z,dbg_x,dbg_y,dbg_z,dba_x,dba_y,dba_z,"
                     "trace_before,trace_after,min_eigen,"
                     "support,n_eff,obs_reason,processing_ms\n");
        const std::string directory = config_.csv_path.substr(
            0, config_.csv_path.find_last_of('/') == std::string::npos
                   ? 0 : config_.csv_path.find_last_of('/') + 1);
        diagnostic_.open(directory + "fusion_safety.csv");
        diagnostic_ << std::setprecision(17)
                    << "t,scan_id,obs_seq,obs_ns,cache,clock_resets,applied,reject,weight,recovery_scale,r3_sigma";
        for (int i = 0; i < 23; ++i)
          for (int j = 0; j < 3; ++j) diagnostic_ << ",K" << i << '_' << j;
        diagnostic_ << '\n';
        covariance_csv_.open(directory + "adaptive_covariance.csv");
        covariance_csv_ << std::setprecision(17)
                        << "t,obs_ns,valid,applied,reject,hx,hy,hz,nis";
        for (const auto *prefix : {"physical","effective","state_innovation"})
          for (int i=0;i<3;++i) for (int j=0;j<3;++j) covariance_csv_ << ',' << prefix << i << j;
        covariance_csv_ << '\n';
        if (config_.joint.mode!="off" || config_.joint.shadow) {
          joint_csv_.open(directory + "joint_fusion.csv");
          if (config_.joint.shadow) shadow_csv_.open(directory + "joint_shadow.csv");
          for (auto *stream : {&joint_csv_,&shadow_csv_}) {
            if (!stream->is_open()) continue;
            *stream << std::setprecision(17)
                    << "t,scan_id,obs_ns,obs_id,geometry_id,geometry_stamp,geometry_age,fallback,rank,dof,"
                       "support,n_eff,dt_ms,applied,reject,nis,weak_var,strong_var,gain_norm,"
                       "dp_weak,dp_strong,dv_weak,dv_strong,prior_pp_weak,prior_vv_weak,"
                       "reduction_pp_weak,reduction_vv_weak,geometry_ms,joint_ms,update_ms,model";
            for (int i=0;i<3;++i) *stream << ",eig" << i;
            for (const auto *prefix : {"physical","contact","joint","degeneracy","projector"})
              for (int i=0;i<3;++i) for (int j=0;j<3;++j) *stream << ',' << prefix << i << j;
            *stream << '\n';
          }
        }
        post_csv_ = std::fopen((directory + "fusion_post.csv").c_str(), "w");
        if (post_csv_ != nullptr) {
          std::fprintf(post_csv_,
                       "t,scan_id,v_after_lidar_x,v_after_lidar_y,v_after_lidar_z,trace_P\n");
        }
      } else {
        RCLCPP_ERROR(node->get_logger(), "cannot open %s", config_.csv_path.c_str());
      }
    }
    if (config_.subscribe) {
      subscription_ = node->create_subscription<go2_leg_odometry::msg::LegVelocity>(
          config_.topic, rclcpp::SensorDataQoS().keep_last(128),
          [this](const go2_leg_odometry::msg::LegVelocity::ConstSharedPtr msg) { observe(*msg); });
    }
    RCLCPP_INFO(node->get_logger(),
                "leg fusion active on %s (covariance=%s, fixed_sigma=%.4f)",
                config_.topic.c_str(), config_.covariance_mode.c_str(), config_.fixed_sigma);
  }

  ~LegFusion() {
    if (csv_ != nullptr) std::fclose(csv_);
    if (post_csv_ != nullptr) std::fclose(post_csv_);
  }

  // `velocity_after_lidar`: the plan asks for the velocity after the iterated
  // LiDAR update of the same scan, which is only known after evaluate() has
  // returned.  The caller therefore reports it back here and it lands in
  // fusion_post.csv, one row per scan that actually took a leg update.
  template <typename State>
  void record_post_lidar(const State &state, const research::Matrix23d &covariance,
                         double lidar_end_time) {
    if (!pending_post_ || post_csv_ == nullptr) return;
    pending_post_ = false;
    if (!state.vel.allFinite()) return;
    std::fprintf(post_csv_, "%.9f,%llu,%.9f,%.9f,%.9f,%.9f\n", lidar_end_time,
                 static_cast<unsigned long long>(pending_scan_), state.vel.x(),
                 state.vel.y(), state.vel.z(), covariance.diagonal().sum());
  }

  void observe(const go2_leg_odometry::msg::LegVelocity &msg) {
    const int64_t stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    constexpr int64_t cache_span = 500'000'000;
    const bool previous_epoch_candidate = std::isfinite(last_scan_time_) &&
        stamp < std::llround(last_scan_time_ * 1e9) - cache_span;
    auto &cache = previous_epoch_candidate ? epoch_candidates_ : observations_;
    if (cache.try_emplace(stamp, Cached{msg, sequence_ + 1, Clock::now()}).second) ++sequence_;
    if (previous_epoch_candidate) {
      // A late packet from the old clock and a real new epoch can both arrive
      // before the first rewound scan. Preserve both until that scan tells us
      // which timestamps belong to the new clock.
      if (cache.size() > 128) {
        const auto first_received = std::min_element(cache.begin(), cache.end(),
            [](const auto &a, const auto &b) { return a.second.sequence < b.second.sequence; });
        cache.erase(first_received);
      }
    } else {
      const auto oldest = cache.rbegin()->first - cache_span;
      cache.erase(cache.begin(), cache.lower_bound(oldest));
    }
  }

  using Clock = std::chrono::steady_clock;

  struct WindowStatus {
    double median_speed=std::numeric_limits<double>::quiet_NaN();
    double valid_ratio=std::numeric_limits<double>::quiet_NaN();
    std::optional<Eigen::Matrix3d> covariance;
  };
  WindowStatus windowStatus(double begin,double end) const {
    WindowStatus result;
    size_t seen=0;
    std::vector<double> speed;
    for (auto it=observations_.lower_bound(std::llround(begin*1e9));
         it!=observations_.end() && it->first<=std::llround(end*1e9);++it) {
      ++seen;
      const auto &m=it->second.message;
      const Eigen::Vector3d v(m.velocity.x,m.velocity.y,m.velocity.z);
      if (!m.valid || m.support_count<config_.min_support || !v.allFinite()) continue;
      speed.push_back(v.norm());
      const Eigen::Matrix3d raw=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(m.covariance.data());
      if (raw.allFinite() && Eigen::LLT<Eigen::Matrix3d>(raw).info()==Eigen::Success) result.covariance=raw;
    }
    if (seen) result.valid_ratio=static_cast<double>(speed.size())/seen;
    if (!speed.empty()) {
      const auto middle=speed.begin()+speed.size()/2;
      std::nth_element(speed.begin(),middle,speed.end());
      result.median_speed=*middle;
    }
    return result;
  }

  std::vector<double> scan_events(double start, double end, int frequency,
      std::optional<Clock::time_point> deadline) const {
    std::vector<double> events;
    if (!(end > start)) return events;
    const int64_t first = std::llround(start * 1e9);
    const int64_t last = std::llround(end * 1e9);
    const int64_t period = 1'000'000'000 / frequency;
    for (int64_t slot = first; slot + period / 2 <= last; slot += period) {
      const int64_t target = slot + period / 2;
      auto match = observations_.end();
      for (auto it = observations_.upper_bound(slot);
           it != observations_.end() && it->first <= std::min(last, slot + period); ++it) {
        if (deadline && it->second.arrival > *deadline) continue;
        if (match == observations_.end() || std::abs(it->first - target) < std::abs(match->first - target))
          match = it;
      }
      if (match == observations_.end()) continue;
      events.push_back(static_cast<double>(match->first) * 1e-9);
    }
    return events;
  }

  void rebase_async_clock(double time) {
    if (time < last_scan_time_ - .5) rebaseClock(time);
  }

  /// Match one observation to the scan end and compute the update.  Nothing is
  /// written to the filter here.
  template <typename State>
  Evaluation<State> evaluate(const State &predicted, const research::Matrix23d &covariance,
                      double lidar_end_time, std::optional<Clock::time_point> arrival_deadline = {},
                      bool inhibit_reset = false, const research::JointGeometry &geometry = {},
                      double geometry_ms = 0.) {
    Evaluation<State> result;
    if (!std::isfinite(lidar_end_time)) return result;
    if (lidar_end_time == last_scan_time_) {
      ++duplicate_scans_;
      return result;
    }
    if (lidar_end_time < last_scan_time_ - .5) {
      rebaseClock(lidar_end_time);
    }
    last_scan_time_ = lidar_end_time;
    ++scan_id_;
    result.scan_id = scan_id_;

    const int64_t scan_stamp = std::llround(lidar_end_time * 1e9);
    const int64_t limit = std::llround(config_.max_time_difference * 1e9);
    auto nearest = nearest_observation(scan_stamp);
    if (arrival_deadline && nearest != observations_.end() &&
        nearest->second.arrival > *arrival_deadline) {
      nearest = observations_.end();
      for (auto it = observations_.lower_bound(scan_stamp - limit);
           it != observations_.end() && it->first <= scan_stamp + limit; ++it) {
        if (it->second.arrival <= *arrival_deadline &&
            (nearest == observations_.end() ||
             std::abs(it->first - scan_stamp) < std::abs(nearest->first - scan_stamp)))
          nearest = it;
      }
    }
    const bool found = nearest != observations_.end();
    const int64_t stamp = found ? nearest->first : -1;
    const bool simultaneous = found && std::abs(scan_stamp - stamp) <= limit;
    const auto *sample = simultaneous ? &nearest->second : nullptr;
    const bool unique =
        sample && (!config_.reject_stale || !last_used_stamp_ || stamp > *last_used_stamp_);
    if (unique) last_used_stamp_ = stamp;
    result.matched = sample != nullptr;
    result.time_difference_ms =
        found ? (scan_stamp - stamp) * 1e-6 : std::numeric_limits<double>::quiet_NaN();
    if (sample != nullptr) {
      result.message = sample->message;
      result.observation_sequence = sample->sequence;
    }

    const Eigen::Matrix3d rotation = predicted.rot.toRotationMatrix();
    const Eigen::Vector3d h_body = rotation.transpose() * predicted.vel;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d z_body = Eigen::Vector3d::Constant(nan);
    Eigen::Matrix3d observation_covariance = Eigen::Matrix3d::Constant(nan);
    Eigen::Matrix3d reported = Eigen::Matrix3d::Constant(nan);
    if (sample) reported = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(
        sample->message.covariance.data());
    const int support = sample ? sample->message.support_count : 0;
    const double effective_support = sample ? sample->message.effective_support : nan;
    const unsigned obs_reason =
        sample ? static_cast<unsigned>(sample->message.reject_reason) : 255u;

    const bool in_dropout = config_.dropout_start >= 0.0 && config_.dropout_duration > 0.0 &&
                            lidar_end_time >= config_.dropout_start &&
                            lidar_end_time < config_.dropout_start + config_.dropout_duration;
    int rejection = 0;
    if (in_dropout) rejection = 250;
    else if (!sample) rejection = 240;
    else if (!unique) rejection = 241;
    else if (!config_.frame.empty() && sample->message.header.frame_id != config_.frame) rejection = 242;
    // A K3 producer can bypass the K4 algorithm, but incoming invalid
    // observations (including not-ready samples) must never drive the filter.
    else if (!sample->message.valid || support < config_.min_support)
      rejection = obs_reason ? static_cast<int>(obs_reason) : 247;
    if (rejection == 0) {
      z_body = Eigen::Vector3d(sample->message.velocity.x, sample->message.velocity.y,
                               sample->message.velocity.z);
      if (!z_body.allFinite() || !reported.allFinite() ||
          !reported.isApprox(reported.transpose(), 1e-10) ||
          Eigen::LLT<Eigen::Matrix3d>(reported).info() != Eigen::Success) rejection = 243;
      else if (config_.speed_limit > 0.0 && z_body.norm() > config_.speed_limit) rejection = 246;
      else if (config_.covariance_mode == "fixed")
        observation_covariance = Eigen::Matrix3d::Identity() * config_.fixed_sigma * config_.fixed_sigma;
      else if (adaptive_) {
        const auto clipped=research::boundedObservationCovariance(reported, config_.adaptive_scale,
                                                                  config_.sigma_min, config_.sigma_max);
        if (clipped) observation_covariance=*clipped;
        else rejection=243;
      } else observation_covariance = reported;
    }
    const bool eligible = schedule_.eligible(scan_id_, lidar_end_time, rejection == 0);
    if (rejection == 0 && !eligible) rejection = 244;
    if (config_.measurement_variance_multiplier != 1.)
      observation_covariance *= config_.measurement_variance_multiplier;
    const double recovery_scale = schedule_.covarianceScale();
    const research::JointDiagnostic joint_meta{lidar_end_time,result.time_difference_ms,effective_support,
        geometry_ms,scan_id_,result.observation_sequence,stamp,support};
    const auto &joint = config_.joint;
    Eigen::Matrix3d contact = observation_covariance;
    Eigen::Matrix3d projector = Eigen::Matrix3d::Identity();
    int dof = 3;
    double joint_ms = 0.;
    if (rejection == 0 && joint.mode!="off") {
      const double began = omp_get_wtime();
      if (joint.mode=="scale") observation_covariance *= joint.scale;
      else if (!geometry.valid() && config_.covariance_mode=="fixed") {
        const auto fallback=research::boundedObservationCovariance(reported,config_.adaptive_scale,
            config_.sigma_min,config_.sigma_max);
        if (fallback) observation_covariance=*fallback;
        else rejection=243;
      } else if (geometry.valid()) {
        if (joint.mode=="j3") {
          dof=geometry.rank;
          projector=rotation.transpose()*geometry.weak*rotation;
          if (!dof) rejection=252;
        } else {
          const double magnitude=joint.mode=="j1" ? joint.gamma : joint.beta*contact.trace()/3.;
          observation_covariance=research::addDirectionalCovariance(contact,rotation,geometry.degeneracy,magnitude);
        }
      }
      joint_ms=(omp_get_wtime()-began)*1000.;
    }
    const auto diagnostic = [&](bool applied, int reason, const research::LegUpdateResult *u) {
      if (joint_csv_.is_open())
        research::logJoint(joint_csv_,joint_meta,geometry,joint.mode,dof,applied,reason,rotation,
                           reported,contact,observation_covariance,covariance,u,joint_ms,result.processing_ms);
      if (!diagnostic_) return;
      diagnostic_ << lidar_end_time << ',' << scan_id_ << ',' << result.observation_sequence
                  << ',' << stamp << ',' << observations_.size() << ',' << clock_resets_
                  << ',' << applied << ',' << reason << ',' << (u ? u->weight : nan)
                  << ',' << recovery_scale << ',' << (sample ? sample->message.sigma : nan);
      for (int i = 0; i < 23; ++i)
        for (int j = 0; j < 3; ++j) diagnostic_ << ',' << (u ? u->gain(i, j) : nan);
      diagnostic_ << '\n';
      if (covariance_csv_) {
        const auto H=research::legObservationJacobian(rotation,h_body);
        const Eigen::Matrix3d innovation=H*covariance*H.transpose();
        const Eigen::Matrix3d effective=observation_covariance*recovery_scale /
                                        (u ? u->weight : 1.);
        covariance_csv_ << lidar_end_time << ',' << stamp << ',' << (sample && sample->message.valid)
                        << ',' << applied << ',' << reason << ',' << h_body.x() << ',' << h_body.y()
                        << ',' << h_body.z() << ',' << (u ? u->nis : nan);
        for (const auto *m : std::array<const Eigen::Matrix3d*,3>{&reported,&effective,&innovation})
          for (int i=0;i<3;++i) for (int j=0;j<3;++j) covariance_csv_ << ',' << (*m)(i,j);
        covariance_csv_ << '\n';
      }
    };
    const bool valid = rejection == 0;
    if (!valid) {
      ++skipped_;
      result.reject_reason = rejection;
      diagnostic(false, rejection, nullptr);
      if (csv_ != nullptr) {
        std::fprintf(csv_,
                     "%.9f,%llu,%llu,%.6f,0,%d,nan,"
                     "nan,nan,nan,%.9f,%.9f,%.9f,nan,nan,nan,"
                     "%.9f,%.9f,%.9f,nan,nan,nan,"
                     "nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,"
                     "nan,nan,nan,%d,%.4f,%u,0\n",
                     lidar_end_time, static_cast<unsigned long long>(scan_id_),
                     static_cast<unsigned long long>(result.observation_sequence),
                     result.time_difference_ms, result.reject_reason,
                     h_body.x(), h_body.y(), h_body.z(),
                     predicted.vel.x(), predicted.vel.y(), predicted.vel.z(), support,
                     effective_support, obs_reason);
      }
      return result;
    }

    research::LegUpdateOptions options;
    options.max_velocity_correction = config_.max_velocity_correction;
    options.max_rotation_correction = config_.max_rotation_correction;
    options.nis_gate = config_.nis_gate;
    options.huber_threshold = config_.huber_threshold;
    const auto transaction=[&](const Eigen::Matrix3d &noise, const Eigen::Matrix3d *projection,
                               State &state, bool primary) {
      auto candidate=research::computeLegUpdate(covariance,rotation,h_body,z_body,noise*recovery_scale,options,projection);
      if (candidate.ok) {
        state.boxplus(candidate.dx);
        if (config_.reset_covariance && !inhibit_reset) {
          research::Matrix23d reset=research::legResetJacobian(predicted,state,candidate.dx);
          if (config_.reset_components == "so3") reset.block<2,2>(21,21).setIdentity();
          if (config_.reset_components == "s2") reset.block<6,6>(3,3).setIdentity();
          const research::Matrix23d transported=reset*candidate.covariance*reset.transpose();
          if (primary) {
            result.reset_norm=(reset-research::Matrix23d::Identity()).norm();
            result.covariance_change=(transported-candidate.covariance).norm()/candidate.covariance.norm();
          }
          candidate.covariance=.5*(transported+transported.transpose());
        }
        candidate.ok=research::validateLegCandidate(state) &&
                     research::validateLegPosterior(candidate.covariance,candidate.min_eigenvalue_after);
        candidate.trace_after=candidate.covariance.trace();
        if (!candidate.ok) candidate.reject=research::LegUpdateReject::kPosterior;
      }
      return candidate;
    };
    if (shadow_csv_.is_open()) {
      const auto record=[&](const std::string &name,const Eigen::Matrix3d &noise,int dimension) {
        const double began=omp_get_wtime();
        State copy=predicted;
        auto update=dimension ? transaction(noise,dimension<3 ? &projector : nullptr,copy,false)
                              : research::LegUpdateResult{};
        research::logJoint(shadow_csv_,joint_meta,geometry,name,dimension,false,
            dimension ? static_cast<int>(update.reject) : 252,rotation,reported,contact,noise,
            covariance,dimension ? &update : nullptr,0.,1000.*(omp_get_wtime()-began));
      };
      projector=rotation.transpose()*geometry.weak*rotation;
      record("a1",.03*.03*Eigen::Matrix3d::Identity(),3);
      record("a6",joint.matched_sigma*joint.matched_sigma*Eigen::Matrix3d::Identity(),3);
      record("r3",contact,3);
      record("j1",geometry.valid() ? research::addDirectionalCovariance(contact,rotation,geometry.degeneracy,joint.gamma) : contact,3);
      record("j2",geometry.valid() ? research::addDirectionalCovariance(contact,rotation,geometry.degeneracy,joint.beta*contact.trace()/3.) : contact,3);
      record("j3",contact,geometry.valid() ? geometry.rank : 3);
    }
    const double start = omp_get_wtime();
    State updated = predicted;
    research::LegUpdateResult update=transaction(observation_covariance,dof<3 ? &projector : nullptr,updated,true);
    result.update = update;
    result.processing_ms = (omp_get_wtime() - start) * 1000.0;

    if (!update.ok) {
      ++skipped_;
      result.reject_reason = static_cast<int>(update.reject);
      diagnostic(false, result.reject_reason, &update);
      if (csv_ != nullptr) {
        std::fprintf(csv_,
                     "%.9f,%llu,%llu,%.6f,0,%d,%.6f,"
                     "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                     "%.9f,%.9f,%.9f,nan,nan,nan,"
                     "nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,"
                     "%.6f,nan,nan,%d,%.4f,%u,%.4f\n",
                     lidar_end_time, static_cast<unsigned long long>(scan_id_),
                     static_cast<unsigned long long>(result.observation_sequence),
                     result.time_difference_ms, result.reject_reason, update.nis, z_body.x(),
                     z_body.y(), z_body.z(), h_body.x(), h_body.y(), h_body.z(),
                     update.residual.x(), update.residual.y(), update.residual.z(),
                     predicted.vel.x(), predicted.vel.y(), predicted.vel.z(),
                     update.trace_before, support, effective_support, obs_reason,
                     result.processing_ms);
      }
      return result;
    }

    const State &before = predicted;
    const Eigen::Vector3d dp = updated.pos - before.pos;
    const Eigen::Vector3d dv = updated.vel - before.vel;
    const Eigen::Vector3d dbg = updated.bg - before.bg;
    const Eigen::Vector3d dba = updated.ba - before.ba;
    const Eigen::Matrix3d delta_rotation =
        before.rot.toRotationMatrix().transpose() * updated.rot.toRotationMatrix();
    const Eigen::AngleAxisd angle_axis(delta_rotation);
    const Eigen::Vector3d dtheta = angle_axis.axis() * angle_axis.angle();

    if (csv_ != nullptr) {
      std::fprintf(csv_,
                   "%.9f,%llu,%llu,%.6f,1,0,%.6f,"
                   "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                   "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                   "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                   "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,"
                   "%.6f,%.6f,%.6e,%d,%.4f,%u,%.4f\n",
                   lidar_end_time, static_cast<unsigned long long>(scan_id_),
                   static_cast<unsigned long long>(result.observation_sequence),
                   result.time_difference_ms, update.nis, z_body.x(), z_body.y(), z_body.z(),
                   h_body.x(), h_body.y(), h_body.z(), update.residual.x(), update.residual.y(),
                   update.residual.z(), before.vel.x(), before.vel.y(), before.vel.z(),
                   updated.vel.x(), updated.vel.y(), updated.vel.z(), dp.x(), dp.y(), dp.z(),
                   dtheta.x(), dtheta.y(), dtheta.z(), dv.x(), dv.y(), dv.z(), dbg.x(), dbg.y(),
                   dbg.z(), dba.x(), dba.y(), dba.z(), update.trace_before, update.trace_after,
                   update.min_eigenvalue_after, support, effective_support, obs_reason,
                   result.processing_ms);
    }

    diagnostic(true, 0, &update);
    schedule_.commit();
    result.candidate.emplace(std::move(updated));
    ++applied_;
    pending_post_ = true;
    pending_scan_ = scan_id_;
    result.applied = true;
    return result;
  }

  uint64_t applied() const { return applied_; }
  uint64_t skipped() const { return skipped_; }

 private:
  struct Cached {
    go2_leg_odometry::msg::LegVelocity message;
    uint64_t sequence;
    Clock::time_point arrival;
  };

  auto nearest_observation(int64_t stamp) const -> std::map<int64_t, Cached>::const_iterator {
    auto nearest = observations_.lower_bound(stamp);
    if (nearest != observations_.begin()) {
      const auto earlier = std::prev(nearest);
      if (nearest == observations_.end() || stamp - earlier->first <= nearest->first - stamp)
        return earlier;
    }
    return nearest;
  }

  Config config_;
  research::LegSchedule schedule_;
  std::ofstream diagnostic_;
  std::ofstream covariance_csv_,joint_csv_,shadow_csv_;
  bool adaptive_{false};
  void rebaseClock(double time) {
    observations_.swap(epoch_candidates_);
    epoch_candidates_.clear();
    const int64_t new_clock = std::llround(time * 1e9);
    observations_.erase(observations_.begin(), observations_.lower_bound(new_clock - 500'000'000));
    observations_.erase(observations_.upper_bound(new_clock + 500'000'000), observations_.end());
    last_used_stamp_.reset();
    schedule_.reset();
    last_scan_time_ = std::numeric_limits<double>::quiet_NaN();
    ++clock_resets_;
  }
  uint64_t clock_resets_{0};
  rclcpp::Subscription<go2_leg_odometry::msg::LegVelocity>::SharedPtr subscription_;
  std::FILE *csv_{nullptr};
  std::FILE *post_csv_{nullptr};
  bool pending_post_{false};
  uint64_t pending_scan_{0};
  std::map<int64_t, Cached> observations_, epoch_candidates_;
  std::optional<int64_t> last_used_stamp_;
  uint64_t sequence_{0};
  uint64_t applied_{0};
  uint64_t skipped_{0};
  uint64_t scan_id_{0};
  uint64_t duplicate_scans_{0};
  double last_scan_time_{std::numeric_limits<double>::quiet_NaN()};
};

}  // namespace go2_leg_odometry_exp
