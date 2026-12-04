#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace myslam {

// Both maps use positive disparity: reverse is computed on flipped R/L images.
inline bool ConsistentStereoMatch(const cv::Mat& left, const cv::Mat& reverse,
                                  int u, int v, double tolerance) {
    if (u < 1 || v < 1 || u >= left.cols - 1 || v >= left.rows - 1) return false;
    const double d = left.at<int16_t>(v, u) / 16.0;
    if (d <= 0.5) return false;
    const int ur = static_cast<int>(std::lround(u - d));
    if (ur < 0 || ur >= left.cols) return false;
    const double dr = reverse.at<int16_t>(v, left.cols - 1 - ur) / 16.0;
    return dr > 0.5 && std::abs(d - dr) <= tolerance;
}

inline bool SimilarDisparity(int16_t fixed, double disparity, double tolerance) {
    const double neighbor = fixed / 16.0;
    return neighbor > 0.5 && std::abs(neighbor - disparity) <= tolerance;
}

enum class DisparitySupport { Invalid, Boundary, Smooth };

inline DisparitySupport LocalDisparitySupport(const cv::Mat& left, int u, int v,
                                              double tolerance) {
    const double disparity = left.at<int16_t>(v, u) / 16.0;
    int similar = 0, adjacent = 0;
    for (int y = v - 1; y <= v + 1; ++y) {
        for (int x = u - 1; x <= u + 1; ++x) {
            if ((x == u && y == v) ||
                !SimilarDisparity(left.at<int16_t>(y, x), disparity, tolerance)) continue;
            ++similar;
            adjacent += x == u || y == v;
        }
    }
    if (similar == 8) return DisparitySupport::Smooth;
    // At a discontinuity, count only directly connected pixels with matching depth.
    return adjacent >= 2 ? DisparitySupport::Boundary : DisparitySupport::Invalid;
}

inline bool ReliableDisparity(const cv::Mat& left, const cv::Mat& reverse,
                              int u, int v, double tolerance) {
    if (!ConsistentStereoMatch(left, reverse, u, v, tolerance)) return false;
    const double disparity = left.at<int16_t>(v, u) / 16.0;
    for (int y = v - 1; y <= v + 1; ++y)
        for (int x = u - 1; x <= u + 1; ++x)
            if (!SimilarDisparity(left.at<int16_t>(y, x), disparity, tolerance)) return false;
    return true;
}

struct StereoDepthEvidence {
    cv::Mat disparity, reverse;
    double fx, fy, cx, cy, fx_baseline;
    double min_depth, max_depth, lr_tolerance, max_depth_uncertainty;
};

// The candidate and the other camera center are expressed in the reference
// optical frame. A nearer surface at the projected pixel is not confirmation.
inline bool SupportsReprojectedDepth(const StereoDepthEvidence& view,
                                     const Eigen::Vector3d& point,
                                     const Eigen::Vector3d& other_camera_center) {
    constexpr double min_lateral_m = 0.08;
    const double depth = point.z();
    if (!point.allFinite() || depth < view.min_depth || depth > view.max_depth ||
        point.cross(other_camera_center).squaredNorm() <
            min_lateral_m * min_lateral_m * point.squaredNorm()) return false;

    const double x = view.fx * point.x() / depth + view.cx;
    const double y = view.fy * point.y() / depth + view.cy;
    if (!(x >= 1 && x < view.disparity.cols - 1 &&
          y >= 1 && y < view.disparity.rows - 1)) return false;
    const int u = static_cast<int>(std::lround(x));
    const int v = static_cast<int>(std::lround(y));
    if (!ConsistentStereoMatch(view.disparity, view.reverse, u, v, view.lr_tolerance) ||
        LocalDisparitySupport(view.disparity, u, v, view.lr_tolerance) ==
            DisparitySupport::Invalid) return false;

    const double measured = view.fx_baseline / (view.disparity.at<int16_t>(v, u) / 16.0);
    const double sensitivity = 0.5 * measured * measured / view.fx_baseline;
    if (measured < view.min_depth || measured > view.max_depth ||
        sensitivity > view.max_depth_uncertainty) return false;
    // Allow a small mapping/quantization margin without growing the gate indefinitely.
    const double gate_m = std::min(0.15, std::max(0.05, sensitivity));
    return std::abs(measured - depth) <= gate_m;
}

}  // namespace myslam
