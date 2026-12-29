#pragma once

namespace research {
class CorrespondenceReplay {
public:
    void open(const std::string &record, const std::string &input)
    {
        if (!record.empty()) output_.open(record, std::ios::binary);
        if (!input.empty()) input_.open(input, std::ios::binary);
        if ((!record.empty() && !output_) || (!input.empty() && !input_))
            throw std::runtime_error("Could not open correspondence trace");
    }

    void scan(double time, std::size_t size, bool in_window)
    {
        recording_ = in_window && output_.is_open();
        fixed_ = in_window && input_.is_open();
        captured_ = false;
        if (!fixed_) return;
        double time_ref;
        std::uint32_t n;
        if (!read_record(input_, time_ref) || !read_record(input_, n) ||
            std::abs(time_ref-time)>1e-6 || n!=size)
            throw std::runtime_error("Fixed correspondence scan/time or point count changed");
        frozen_.resize(n);
        for (auto &neighbors : frozen_) {
            std::uint8_t count;
            if (!read_record(input_, count) || count>NUM_MATCH_POINTS)
                throw std::runtime_error("Corrupt fixed correspondence");
            neighbors.resize(count);
            for (auto &point : neighbors) {
                if (!read_record(input_, point.x) || !read_record(input_, point.y) ||
                    !read_record(input_, point.z) || !read_record(input_, point.intensity))
                    throw std::runtime_error("Truncated fixed correspondence");
            }
        }
    }

    bool fixed() const { return fixed_; }
    const PointVector &neighbors(std::size_t index) const { return frozen_[index]; }

    void record(double time, const std::vector<PointVector> &correspondences)
    {
        if (!recording_ || captured_) return;
        captured_ = true;
        const auto n = static_cast<std::uint32_t>(correspondences.size());
        write(time);
        write(n);
        for (const auto &neighbors : correspondences) {
            write(static_cast<std::uint8_t>(neighbors.size()));
            for (const auto &point : neighbors) {
                write(point.x);
                write(point.y);
                write(point.z);
                write(point.intensity);
            }
        }
    }

private:
    template <typename T> void write(const T &value) {
        output_.write(reinterpret_cast<const char *>(&value),sizeof(value));
    }
    std::vector<PointVector> frozen_;
    std::ifstream input_;
    std::ofstream output_;
    bool fixed_{false}, recording_{false}, captured_{false};
};
}
