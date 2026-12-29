#pragma once

#include <cstring>
#include <type_traits>

namespace research {
class NumericalFingerprint {
public:
    template <typename Scalar>
    void add(Scalar value)
    {
        static_assert(std::is_arithmetic_v<Scalar>);
        unsigned char bytes[sizeof(value)];
        std::memcpy(bytes, &value, sizeof(value));
        for (const auto byte : bytes) {
            hash_ ^= byte;
            hash_ *= 1099511628211ULL;
        }
    }

    template <typename Vector>
    void vector(const Vector &value)
    {
        for (Eigen::Index i = 0; i < value.size(); ++i) add(value.derived().coeff(i));
    }

    template <typename Point>
    void xyz(const Point &point)
    {
        add(point.x);
        add(point.y);
        add(point.z);
    }

    std::uint64_t value() const { return hash_; }

private:
    std::uint64_t hash_{14695981039346656037ULL};
};

inline std::uint64_t state_fingerprint(const state_ikfom &state)
{
    NumericalFingerprint hash;
    hash.vector(state.pos);
    hash.vector(state.rot.coeffs());
    hash.vector(state.offset_R_L_I.coeffs());
    hash.vector(state.offset_T_L_I);
    hash.vector(state.vel);
    hash.vector(state.bg);
    hash.vector(state.ba);
    hash.vector(state.grav.get_vect());
    return hash.value();
}

class StageDetail {
public:
    void open(const std::filesystem::path &path)
    {
        out_.open(path / "stage_detail.csv");
        if (!out_) throw std::runtime_error("Unable to open detailed stage trace");
        out_ << std::setprecision(17)
             << "t,imu,leg_observation,pred_state,leg_state,lidar_state,pred_cov,leg_cov,lidar_cov,"
                "correspondence,map_snapshot,reset_norm,covariance_change,wait_ms,observation_arrival,"
                "sample_stamp,timed_out";
        for (const auto *prefix : {"pred", "leg"}) {
            for (int row = 0; row < 3; ++row)
                for (int col = 0; col < 3; ++col)
                    out_ << ',' << prefix << "_vv" << row << col;
        }
        for (const auto *phase : {"pred", "leg", "post"})
            for (const char axis : std::string("xyz")) out_ << ',' << phase << "_gravity_" << axis;
        out_ << '\n';
    }

    bool enabled() const { return out_.is_open(); }

    void frame(double t, const MeasureGroup &measure, const state_ikfom &pred,
               const state_ikfom &leg, const state_ikfom &post,
               const Matrix23d &pred_p, const Matrix23d &leg_p, const Matrix23d &post_p,
               std::uint64_t match, std::uint64_t map, std::uint64_t observation,
               double reset, double covariance_change, double wait_ms,
               double arrival, std::int64_t stamp, bool timed_out)
    {
        NumericalFingerprint imu;
        for (const auto &msg : measure.imu) {
            imu.add(rclcpp::Time(msg->header.stamp).nanoseconds());
            imu.xyz(msg->angular_velocity);
            imu.xyz(msg->linear_acceleration);
        }
        out_ << t << ',' << imu.value() << ',' << observation << ',' << state_fingerprint(pred)
             << ',' << state_fingerprint(leg) << ',' << state_fingerprint(post);
        for (const auto *p : {&pred_p, &leg_p, &post_p}) {
            NumericalFingerprint cov;
            cov.vector(*p);
            out_ << ',' << cov.value();
        }
        out_ << ',' << match << ',' << map << ',' << reset << ',' << covariance_change
             << ',' << wait_ms << ',' << arrival << ',' << stamp << ',' << timed_out;
        for (const auto *p : {&pred_p, &leg_p}) {
            for (int row = 12; row < 15; ++row)
                for (int col = 12; col < 15; ++col)
                    out_ << ',' << (*p)(row, col);
        }
        for (const auto *s : {&pred, &leg, &post})
            for (int i = 0; i < 3; ++i) out_ << ',' << s->grav.get_vect()[i];
        out_ << '\n';
    }

private:
    std::ofstream out_;
};
}
