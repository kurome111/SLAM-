#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "myslam/occupancy_history.h"
#include "../test/occupancy_reference.h"

namespace ref = occupancy_reference;
using Clock = std::chrono::steady_clock;
using myslam::OccupancyHistory;
namespace {
double Milliseconds(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
ref::Scan MakeScan(size_t i, size_t point_count) {
    const double angle = .04 * i;
    auto pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(2.4 * std::cos(angle), 2.4 * std::sin(angle), .25);
    pose.linear() = Eigen::AngleAxisd(angle + 1.5707963267948966,
        Eigen::Vector3d::UnitZ()).toRotationMatrix();
    ref::Points points;
    points.reserve(point_count);
    for (size_t p = 0; p < point_count; ++p) {
        const double bearing = -.5 + (p % 101) * .01;
        const double range = .6 + ((p * 37 + i * 11) % 270) * .01;
        const double z = p % 3 ? .25 + (p % 7) * .08 : -.25;
        points.emplace_back(range * std::cos(bearing), range * std::sin(bearing), z);
    }
    return {static_cast<int64_t>(i + 1) * 100000000LL, std::move(points), pose};
}
void Check(const std::vector<int8_t>& actual, const std::vector<int8_t>& expected,
           const char* phase) {
    if (actual != expected) throw std::runtime_error(std::string(phase) + ": grid differs from uncached reference");
}
}  // namespace

int main() {
    try {
        constexpr size_t scan_count = 2000, point_count = 500, correction_count = 12;
        const ref::Config config;
        // A small resident budget forces old camera points through the real
        // archive, rather than benchmarking corrections with all points in RAM.
        OccupancyHistory map(config.resolution, config.width, config.height,
            config.origin_x, config.origin_y, config.min_height, config.max_height, 64, true);
        OccupancyHistory::Poses poses;
        std::vector<ref::Scan> scans;
        scans.reserve(scan_count + 1);
        std::vector<int8_t> grid;
        const auto setup_start = Clock::now();
        for (size_t i = 0; i < scan_count; ++i) {
            scans.push_back(MakeScan(i, point_count));
            poses[scans.back().stamp] = scans.back().pose;
            map.Add(scans.back().stamp, scans.back().points);
            if ((i + 1) % 30 == 0 || i + 1 == scan_count) map.UpdatePoses(poses);
        }
        map.Rebuild(grid);
        const double initial_cached_ms = Milliseconds(setup_start);
        if (map.size() != scan_count || map.dropped()) throw std::runtime_error("history capacity regression");
        auto started = Clock::now();
        auto expected = ref::Rebuild(config, scans);
        const double initial_reference_ms = Milliseconds(started);
        Check(grid, expected, "initial");

        scans.push_back(MakeScan(scan_count, point_count));
        poses[scans.back().stamp] = scans.back().pose;
        map.Add(scans.back().stamp, scans.back().points);
        map.UpdatePoses(poses);
        started = Clock::now();
        map.Rebuild(grid);
        const double append_ms = Milliseconds(started);
        const auto append_stats = map.rebuild_stats();
        if (!append_stats.incremental || append_stats.projected_scans != 1)
            throw std::runtime_error("append must project only its new scan");
        started = Clock::now();
        expected = ref::Rebuild(config, scans);
        const double append_reference_ms = Milliseconds(started);
        Check(grid, expected, "append");

        for (size_t i = 0; i < correction_count; ++i) {
            // Correct the oldest archived observations, not the resident tail.
            scans[i * 13].pose.translation() += Eigen::Vector3d(.12, -.08, 0);
            poses[scans[i * 13].stamp] = scans[i * 13].pose;
        }
        map.UpdatePoses(poses);
        started = Clock::now();
        map.Rebuild(grid);
        const double correction_ms = Milliseconds(started);
        const auto correction_stats = map.rebuild_stats();
        if (correction_stats.incremental || correction_stats.projected_scans != correction_count)
            throw std::runtime_error("loop correction must project only changed scans");
        started = Clock::now();
        expected = ref::Rebuild(config, scans);
        const double correction_reference_ms = Milliseconds(started);
        Check(grid, expected, "correction");
        // A global correction invalidates every cache; measure this boundary
        // too, rather than extrapolating sparse-loop timings to all loop events.
        for (auto& scan : scans) {
            scan.pose.translation() += Eigen::Vector3d(-.09, .13, 0);
            scan.pose.linear() = Eigen::AngleAxisd(.02, Eigen::Vector3d::UnitZ()).toRotationMatrix() * scan.pose.linear();
            poses[scan.stamp] = scan.pose;
        }
        map.UpdatePoses(poses);
        started = Clock::now();
        map.Rebuild(grid);
        const double global_correction_ms = Milliseconds(started);
        const auto global_stats = map.rebuild_stats();
        if (global_stats.projected_scans != scans.size() || global_stats.incremental)
            throw std::runtime_error("global correction must project all scans");
        started = Clock::now();
        expected = ref::Rebuild(config, scans);
        const double global_reference_ms = Milliseconds(started);
        Check(grid, expected, "global correction");
        started = Clock::now();
        if (map.Rebuild(grid)) throw std::runtime_error("unchanged map should not rebuild");
        const double unchanged_ms = Milliseconds(started);

        // Machine-readable report; times are observations, not test thresholds.
        std::cout << std::fixed << std::setprecision(3)
            << "{\n  \"initial_scans\": " << scan_count
            << ",\n  \"final_scans\": " << map.size()
            << ",\n  \"points_per_scan\": " << point_count
            << ",\n  \"grid_width\": " << config.width
            << ",\n  \"grid_height\": " << config.height
            << ",\n  \"resolution_m\": " << config.resolution
            << ",\n  \"resident_scans\": " << map.resident_scans()
            << ",\n  \"archived_scans\": " << map.archived_scans()
            << ",\n  \"archive_bytes\": " << map.archive_bytes()
            << ",\n  \"initial_setup_and_cached_rebuild_ms\": " << initial_cached_ms
            << ",\n  \"initial_reference_full_rebuild_ms\": " << initial_reference_ms
            << ",\n  \"append_cached_ms\": " << append_ms
            << ",\n  \"append_reference_full_rebuild_ms\": " << append_reference_ms
            << ",\n  \"append_projected_scans\": " << append_stats.projected_scans
            << ",\n  \"correction_cached_ms\": " << correction_ms
            << ",\n  \"correction_reference_full_rebuild_ms\": " << correction_reference_ms
            << ",\n  \"correction_projected_scans\": " << correction_stats.projected_scans
            << ",\n  \"correction_replayed_scans\": " << correction_stats.replayed_scans
            << ",\n  \"correction_replayed_votes\": " << correction_stats.replayed_votes
            << ",\n  \"global_correction_cached_ms\": " << global_correction_ms
            << ",\n  \"global_correction_reference_ms\": " << global_reference_ms
            << ",\n  \"global_correction_projected_scans\": " << global_stats.projected_scans
            << ",\n  \"unchanged_ms\": " << unchanged_ms
            << ",\n  \"grid_matches_reference\": true\n}\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "occupancy benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
