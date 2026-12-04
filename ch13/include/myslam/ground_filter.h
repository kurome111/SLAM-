#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace myslam {
struct GroundPlane {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
    double offset = 0;
    bool fitted = false;
    double Height(const Eigen::Vector3d& p) const {
        return normal.dot(p) + offset;
    }
};

// Flat-floor robot prior: only near-z=0 samples may support ground. A wall or
// tabletop must not become "ground" just because it is the largest plane.
inline GroundPlane EstimateGround(const std::vector<Eigen::Vector3d>& points) {
    std::vector<Eigen::Vector3d> candidates;
    for (const auto& p : points)
        if (p.allFinite() && std::abs(p.z()) < 0.15) candidates.push_back(p);
    GroundPlane best;
    if (candidates.size() < 30) return best;
    std::mt19937 rng(17);
    std::uniform_int_distribution<size_t> choose(0, candidates.size() - 1);
    size_t best_count = 0;
    for (int trial = 0; trial < 100; ++trial) {
        const auto& a = candidates[choose(rng)];
        const auto& b = candidates[choose(rng)];
        const auto& c = candidates[choose(rng)];
        Eigen::Vector3d n = (b - a).cross(c - a);
        if (n.norm() < 1e-6) continue;
        n.normalize();
        if (n.z() < 0) n = -n;
        if (n.z() < std::cos(10.0 * 3.141592653589793 / 180.0)) continue;
        const double offset = -n.dot(a);
        if (std::abs(offset) > 0.08) continue;
        size_t count = 0;
        Eigen::Vector2d sum = Eigen::Vector2d::Zero();
        Eigen::Matrix2d products = Eigen::Matrix2d::Zero();
        for (const auto& p : candidates) {
            if (std::abs(n.dot(p) + offset) > 0.03) continue;
            ++count;
            sum += p.head<2>();
            products += p.head<2>() * p.head<2>().transpose();
        }
        if (count < 30 || count < candidates.size() * 0.5 || count <= best_count) continue;
        const Eigen::Matrix2d cov = products / count - (sum / count) * (sum / count).transpose();
        // Require a 2-D support patch, not a line of wall-floor intersections.
        const double smallest = (cov.trace() - std::sqrt(std::max(0.0,
            cov.trace() * cov.trace() - 4 * cov.determinant()))) * 0.5;
        if (smallest < 0.01) continue;
        best.normal = n;
        best.offset = offset;
        best.fitted = true;
        best_count = count;
    }
    return best;
}
}  // namespace myslam
