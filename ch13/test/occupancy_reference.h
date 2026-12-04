#pragma once

// Uncached historical mapper: keep original camera points and raycast every
// scan on every call, independently of the archive and contribution cache.
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "myslam/ground_filter.h"

namespace occupancy_reference {
using Points = std::vector<Eigen::Vector3f>;
struct Scan { int64_t stamp; Points points; Eigen::Isometry3d pose; };
struct Config {
    double resolution = .05;
    int width = 240, height = 240;
    double origin_x = -6, origin_y = -6;
    double min_height = .08, max_height = 1.4;
    bool filter_ground = true;
};
inline bool Cell(const Config& c, const Eigen::Vector3d& p, int& x, int& y) {
    if (!p.allFinite()) return false;
    const double gx = std::floor((p.x() - c.origin_x) / c.resolution);
    const double gy = std::floor((p.y() - c.origin_y) / c.resolution);
    if (gx < 0 || gx >= c.width || gy < 0 || gy >= c.height) return false;
    x = static_cast<int>(gx); y = static_cast<int>(gy);
    return true;
}
inline std::vector<int8_t> Rebuild(const Config& c, const std::vector<Scan>& scans) {
    const size_t count = static_cast<size_t>(c.width) * c.height;
    std::vector<float> odds(count, 0);
    std::vector<uint8_t> observed(count, 0), votes(count, 0);
    std::vector<size_t> touched;
    const auto vote = [&](size_t cell, uint8_t value) {
        if (!votes[cell]) touched.push_back(cell);
        votes[cell] |= value;
    };
    for (const auto& scan : scans) {
        touched.clear();
        int sx, sy;
        if (!Cell(c, scan.pose.translation(), sx, sy)) continue;
        std::vector<Eigen::Vector3d> world;
        world.reserve(scan.points.size());
        for (const auto& point : scan.points) world.push_back(scan.pose * point.cast<double>());
        const myslam::GroundPlane ground = c.filter_ground ?
            myslam::EstimateGround(world) : myslam::GroundPlane();
        for (const auto& point : world) {
            const double height = ground.Height(point);
            if (!point.allFinite() || height < -.05 || height > c.max_height) continue;
            int ex, ey;
            if (!Cell(c, point, ex, ey)) continue;
            int x = sx, y = sy;
            const int dx = std::abs(ex - x), step_x = x < ex ? 1 : -1;
            const int dy = -std::abs(ey - y), step_y = y < ey ? 1 : -1;
            int error = dx + dy;
            while (x != ex || y != ey) {
                vote(static_cast<size_t>(y) * c.width + x, 1);
                const int twice = 2 * error;
                if (twice >= dy) { error += dy; x += step_x; }
                if (twice <= dx) { error += dx; y += step_y; }
            }
            vote(static_cast<size_t>(ey) * c.width + ex, height >= c.min_height ? 2 : 1);
        }
        for (const auto cell : touched) {
            observed[cell] = 1;
            odds[cell] = std::max(-2.5f, std::min(3.5f,
                odds[cell] + ((votes[cell] & 2) ? .85f : -.35f)));
            votes[cell] = 0;
        }
    }
    std::vector<int8_t> output(count, -1);
    for (size_t i = 0; i < count; ++i) {
        if (!observed[i]) continue;
        const double p = 1.0 / (1.0 + std::exp(-odds[i]));
        output[i] = p >= .65 ? 100 : (p <= .40 ? 0 : 50);
    }
    return output;
}
}  // namespace occupancy_reference
