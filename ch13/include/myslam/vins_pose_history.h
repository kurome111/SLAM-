#pragma once

#include <Eigen/Geometry>
#include <Eigen/StdVector>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <map>

namespace myslam {

// Adapt official VINS IMU poses and loop-optimized keyframe IMU poses to
// image-time history. This does not add measurements to the VINS estimator.
class VinsPoseHistory {
 public:
    using Pose = Eigen::Isometry3d;
    using Poses = std::map<int64_t, Pose, std::less<int64_t>,
        Eigen::aligned_allocator<std::pair<const int64_t, Pose>>>;

    explicit VinsPoseHistory(int64_t max_gap_ns = 200000000)
        : max_gap_ns_(max_gap_ns) {}

    static Pose Interpolate(const Pose& a, const Pose& b, double alpha) {
        Pose result = Pose::Identity();
        result.translation() = (1 - alpha) * a.translation() + alpha * b.translation();
        result.linear() = Eigen::Quaterniond(a.rotation()).slerp(
            alpha, Eigen::Quaterniond(b.rotation())).normalized().toRotationMatrix();
        return result;
    }

    static bool Sample(const Poses& poses, int64_t stamp, int64_t max_gap,
                       Pose& result, bool clamp = false) {
        if (poses.empty()) return false;
        auto next = poses.lower_bound(stamp);
        if (next != poses.end() && next->first - stamp <= 1000) {
            result = next->second;
            return true;
        }
        if (next != poses.begin()) {
            const auto previous = std::prev(next);
            if (stamp - previous->first <= 1000) {
                result = previous->second;
                return true;
            }
        }
        if (next == poses.begin() || next == poses.end()) {
            if (!clamp) return false;
            result = next == poses.begin() ? next->second : poses.rbegin()->second;
            return true;
        }
        const auto previous = std::prev(next);
        const int64_t gap = next->first - previous->first;
        if (max_gap > 0 && gap > max_gap) return false;
        result = Interpolate(previous->second, next->second,
            double(stamp - previous->first) / double(gap));
        return true;
    }

    void AddRaw(int64_t stamp, const Pose& pose) { raw_[stamp] = pose; }
    void AddKeyframe(int64_t stamp, const Pose& pose) {
        keyframes_[stamp] = pose;
        RebuildCorrections();
    }
    void SetOptimized(const Poses& poses) {
        optimized_ = poses;
        RebuildCorrections();
    }
    bool RawAt(int64_t stamp, Pose& pose) const {
        return Sample(raw_, stamp, max_gap_ns_, pose);
    }
    Pose CorrectionAt(int64_t stamp) const {
        Pose correction = Pose::Identity();
        Sample(corrections_, stamp, 0, correction, true);
        return correction;
    }
    bool At(int64_t stamp, Pose& pose) const {
        if (!RawAt(stamp, pose)) return false;
        pose = CorrectionAt(stamp) * pose;
        return true;
    }
    size_t corrections() const { return corrections_.size(); }
    size_t samples() const { return raw_.size(); }

 private:
    void RebuildCorrections() {
        corrections_.clear();
        for (const auto& item : optimized_) {
            Pose raw;
            // Use official keyframe_pose, which includes local window BA,
            // rather than an earlier published odometry at the same time.
            if (Sample(keyframes_, item.first, 0, raw)) {
                const auto found = keyframes_.lower_bound(item.first - 1000);
                if (found != keyframes_.end() && std::abs(found->first - item.first) <= 1000)
                    corrections_[item.first] = item.second * raw.inverse();
            }
        }
    }
    int64_t max_gap_ns_;
    Poses raw_, keyframes_, optimized_, corrections_;
};

}  // namespace myslam
