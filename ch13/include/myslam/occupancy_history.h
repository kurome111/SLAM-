#pragma once

#include <Eigen/Geometry>
#include <Eigen/StdVector>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "myslam/ground_filter.h"
#include "myslam/occupancy_scan_archive.h"
#include "myslam/stereo_depth_filter.h"

namespace myslam {

// Keep camera-local measurements so a loop correction can move every old
// observation. The budget limits resident point clouds, never map coverage.
class OccupancyHistory {
 public:
    using Points = OccupancyScanArchive::Points;
    using Poses = std::map<int64_t, Eigen::Isometry3d, std::less<int64_t>,
        Eigen::aligned_allocator<std::pair<const int64_t, Eigen::Isometry3d>>>;
    // Packed sparse vote: (cell << 1) | occupied. One vote per scan/cell.
    using Votes = std::vector<uint32_t>;
    struct Scan {
        int64_t stamp;
        Points points;
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        GroundPlane ground;
        Votes votes;
        OccupancyScanArchive::Record record{};
        bool archived = false, projection_dirty = true;
    };
    struct UpdateStats {
        size_t confirmed_depth_points = 0;
        size_t new_scans = 0, corrected_scans = 0, missing_poses = 0;
        double max_translation_m = 0, max_rotation_rad = 0;
    };
    struct RebuildStats {
        size_t projected_scans = 0, replayed_scans = 0;
        size_t replayed_votes = 0, applied_votes = 0;
        bool incremental = false;
    };
    OccupancyHistory(double resolution, int width, int height,
                     double origin_x, double origin_y, double min_height,
                     double max_height, size_t max_scans = 2000,
                     bool filter_ground = true,
                     const std::string& archive_prefix = "")
        : resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y),
          min_height_(min_height), max_height_(max_height), width_(width),
          height_(height), max_scans_(std::max(size_t(1), max_scans)),
          filter_ground_(filter_ground), archive_(archive_prefix) {
        const uint64_t cells = width > 0 && height > 0
            ? uint64_t(width) * uint64_t(height) : 0;
        if (!std::isfinite(resolution) || resolution <= 0 || !cells ||
            cells > uint64_t(std::numeric_limits<uint32_t>::max()) / 2) {
            throw std::invalid_argument("Invalid occupancy grid dimensions");
        }
        odds_.assign(cells, 0);
        observed_.assign(cells, 0);
        cell_votes_.assign(cells, 0);
        endpoint_votes_.assign(cells, 0);
    }

    void Add(int64_t stamp, Points points, Points candidates = {},
             std::unique_ptr<StereoDepthEvidence> evidence = nullptr) {
        if (stamp <= last_stamp_) return;
        last_stamp_ = stamp;
        if (points.empty() && candidates.empty()) return;
        PendingScan pending{};
        pending.scan.stamp = stamp;
        pending.scan.points = std::move(points);
        pending.candidates = std::move(candidates);
        pending.evidence = std::move(evidence);
        pending_.push_back(std::move(pending));
        if (pending_.size() > 60) { pending_.pop_front(); ++dropped_; }
    }

    // Only tolerate floating-point seconds conversion (1 us), never match an
    // adjacent image or a latest-TF fallback. No pose means no map insertion.
    static Poses::const_iterator FindPose(const Poses& poses, int64_t stamp) {
        auto it = poses.lower_bound(stamp);
        if (it != poses.end() && it->first - stamp <= 1000) return it;
        if (it != poses.begin()) {
            --it;
            if (stamp - it->first <= 1000) return it;
        }
        return poses.end();
    }

    void UpdatePoses(const Poses& poses) {
        update_stats_ = UpdateStats();
        for (size_t i = 0; i < scans_.size(); ++i) {
            auto& scan = scans_[i];
            const auto it = FindPose(poses, scan.stamp);
            if (it == poses.end()) { ++update_stats_.missing_poses; continue; }
            const auto delta = scan.pose.inverse() * it->second;
            const double translation = delta.translation().norm();
            const double rotation = Eigen::AngleAxisd(delta.rotation()).angle();
            if (translation > 0.005 || rotation > 0.001) {
                ++update_stats_.corrected_scans;
                update_stats_.max_translation_m = std::max(update_stats_.max_translation_m, translation);
                update_stats_.max_rotation_rad = std::max(update_stats_.max_rotation_rad, rotation);
                scan.pose = it->second;
                scan.projection_dirty = true;
                if (i < integrated_scans_) replay_required_ = true;
                dirty_ = true;
            }
        }
        for (auto it = pending_.begin(); it != pending_.end();) {
            auto& scan = it->scan;
            const auto pose = FindPose(poses, scan.stamp);
            if (pose == poses.end()) { ++it; continue; }
            bool keep = true;
            // Retain distinct views even when their candidates have not cast votes.
            const auto last_view = recent_depth_views_.empty()
                ? poses.end() : FindPose(poses, recent_depth_views_.back().stamp);
            if (it->evidence && last_view != poses.end()) {
                keep = SeparatedView(last_view->second, pose->second);
            } else if (!scans_.empty()) {
                keep = SeparatedView(scans_.back().pose, pose->second);
            }
            if (keep) {
                scan.pose = pose->second;
                if (it->evidence) ConfirmDepth(*it, poses);
                if (!scan.points.empty()) {
                    scans_.push_back(std::move(scan));
                    resident_.push_back(scans_.size() - 1);
                    ArchiveOverflow();
                    ++update_stats_.new_scans;
                    dirty_ = true;
                }
            }
            it = pending_.erase(it);
        }
    }

    // Append new evidence without replaying old scans. A historical correction
    // invalidates only that scan's projection, then replays cached sparse votes
    // in their original acceptance order: clipped log-odds cannot be undone
    // by subtraction.
    bool Rebuild(std::vector<int8_t>& output) {
        rebuild_stats_ = RebuildStats();
        if (!dirty_) return false;
        for (auto& scan : scans_) {
            if (!scan.projection_dirty) continue;
            Project(scan);
            ++rebuild_stats_.projected_scans;
        }
        const size_t first = replay_required_ ? 0 : integrated_scans_;
        rebuild_stats_.incremental = !replay_required_;
        if (replay_required_) {
            std::fill(odds_.begin(), odds_.end(), 0);
            std::fill(observed_.begin(), observed_.end(), 0);
            rebuild_stats_.replayed_scans = scans_.size();
        }
        for (size_t s = first; s < scans_.size(); ++s) {
            for (const auto vote : scans_[s].votes) {
                const size_t cell = vote >> 1;
                observed_[cell] = true;
                odds_[cell] = std::max(-2.5f, std::min(3.5f,
                    odds_[cell] + ((vote & 1) ? 0.85f : -0.35f)));
            }
            rebuild_stats_.applied_votes += scans_[s].votes.size();
        }
        if (replay_required_)
            rebuild_stats_.replayed_votes = rebuild_stats_.applied_votes;
        output.assign(odds_.size(), -1);
        for (size_t i = 0; i < odds_.size(); ++i) {
            if (!observed_[i]) continue;
            const double p = 1.0 / (1.0 + std::exp(-odds_[i]));
            output[i] = p >= 0.65 ? 100 : (p <= 0.40 ? 0 : 50);
        }
        integrated_scans_ = scans_.size();
        replay_required_ = dirty_ = false;
        return true;
    }
    template <class Visitor>
    void ForEachObservation(Visitor visit) const {
        for (const auto& scan : scans_) {
            if (scan.archived) {
                const auto points = archive_.Read(scan.record);
                visit(scan.pose, points);
            } else {
                visit(scan.pose, scan.points);
            }
        }
    }

    size_t size() const { return scans_.size(); }
    size_t pending() const { return pending_.size(); }
    size_t dropped() const { return dropped_; }  // Only pending-queue overflow.
    size_t resident_scans() const { return resident_.size(); }
    size_t archived_scans() const { return scans_.size() - resident_.size(); }
    uint64_t archive_bytes() const { return archive_.bytes(); }
    std::string archive_path() const { return archive_.path(); }
    size_t cached_votes() const { return cached_votes_; }
    const UpdateStats& update_stats() const { return update_stats_; }
    const RebuildStats& rebuild_stats() const { return rebuild_stats_; }

 private:
    struct PendingScan {
        Scan scan;
        Points candidates;
        std::unique_ptr<StereoDepthEvidence> evidence;
    };
    struct RecentDepthView {
        int64_t stamp;
        std::unique_ptr<StereoDepthEvidence> evidence;
    };

    static bool SeparatedView(const Eigen::Isometry3d& previous,
                              const Eigen::Isometry3d& current) {
        const auto delta = previous.inverse() * current;
        return delta.translation().norm() >= 0.08 ||
               Eigen::AngleAxisd(delta.rotation()).angle() >= 0.05;
    }

    void ConfirmDepth(PendingScan& pending, const Poses& poses) {
        auto& scan = pending.scan;
        // Use the latest optimized poses from the same path snapshot for both views.
        // Store only admitted current-frame points in the usual replayable history.
        Points remaining = std::move(pending.candidates);
        for (auto view = recent_depth_views_.rbegin();
             view != recent_depth_views_.rend() && !remaining.empty(); ++view) {
            const auto pose = FindPose(poses, view->stamp);
            if (pose == poses.end()) continue;
            const Eigen::Isometry3d relative = pose->second.inverse() * scan.pose;
            if (relative.translation().squaredNorm() < 0.08 * 0.08) continue;
            size_t unconfirmed = 0;
            for (const auto& point : remaining) {
                if (SupportsReprojectedDepth(*view->evidence, relative * point.cast<double>(),
                                             relative.translation())) {
                    scan.points.push_back(point);
                    ++update_stats_.confirmed_depth_points;
                } else {
                    remaining[unconfirmed++] = point;
                }
            }
            remaining.resize(unconfirmed);
        }
        recent_depth_views_.push_back({scan.stamp, std::move(pending.evidence)});
        if (recent_depth_views_.size() > 8) recent_depth_views_.pop_front();
    }

    void ArchiveOverflow() {
        while (resident_.size() > max_scans_) {
            auto& scan = scans_[resident_.front()];
            // Commit before releasing points. I/O failure propagates instead
            // of silently dropping evidence and continuing with a stale map.
            scan.record = archive_.Append(scan.stamp, scan.points);
            scan.archived = true;
            Points().swap(scan.points);
            resident_.pop_front();
        }
    }

    void Project(Scan& scan) {
        Points restored;
        if (scan.archived) restored = archive_.Read(scan.record);
        const auto& points = scan.archived ? restored : scan.points;
        cached_votes_ -= scan.votes.size();
        scan.votes.clear();
        int sx, sy;
        if (!Cell(scan.pose.translation(), sx, sy)) {
            scan.projection_dirty = false;
            return;
        }
        std::vector<Eigen::Vector3d> world_points;
        world_points.reserve(points.size());
        for (const auto& p : points) world_points.push_back(scan.pose * p.cast<double>());
        scan.ground = filter_ground_ ? EstimateGround(world_points) : GroundPlane();
        endpoint_cells_.clear();
        for (const auto& world : world_points) {
            const double height = scan.ground.Height(world);
            // Do not let ceiling rays erase obstacles in a 2-D projection.
            if (!world.allFinite() || height < -0.05 || height > max_height_) continue;
            int ex, ey;
            if (!Cell(world, ex, ey)) continue;
            const size_t cell = ey * width_ + ex;
            if (!endpoint_votes_[cell]) endpoint_cells_.push_back(cell);
            endpoint_votes_[cell] |= height >= min_height_ ? 2 : 1;
        }
        touched_.clear();
        const auto vote = [&](size_t cell, uint8_t value) {
            if (!cell_votes_[cell]) touched_.push_back(cell);
            cell_votes_[cell] |= value;
        };
        // Rays with identical start/end cells traverse the same grid cells.
        // Merge their endpoints before tracing; occupied evidence wins.
        for (const size_t cell : endpoint_cells_) {
            const int ex = cell % width_, ey = cell / width_;
            int x = sx, y = sy;
            const int dx = std::abs(ex - x), step_x = x < ex ? 1 : -1;
            const int dy = -std::abs(ey - y), step_y = y < ey ? 1 : -1;
            int error = dx + dy;
            while (x != ex || y != ey) {
                vote(y * width_ + x, 1);
                const int twice = 2 * error;
                if (twice >= dy) { error += dy; x += step_x; }
                if (twice <= dx) { error += dx; y += step_y; }
            }
            vote(cell, endpoint_votes_[cell]);
            endpoint_votes_[cell] = 0;
        }
        scan.votes.reserve(touched_.size());
        for (const size_t cell : touched_) {
            scan.votes.push_back(uint32_t(cell << 1) | ((cell_votes_[cell] & 2) ? 1 : 0));
            cell_votes_[cell] = 0;
        }
        cached_votes_ += scan.votes.size();
        scan.projection_dirty = false;
    }

    bool Cell(const Eigen::Vector3d& p, int& x, int& y) const {
        if (!p.allFinite()) return false;
        const double gx = std::floor((p.x() - origin_x_) / resolution_);
        const double gy = std::floor((p.y() - origin_y_) / resolution_);
        if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) return false;
        x = static_cast<int>(gx);
        y = static_cast<int>(gy);
        return true;
    }
    double resolution_, origin_x_, origin_y_, min_height_, max_height_;
    int width_, height_;
    size_t max_scans_, dropped_ = 0, integrated_scans_ = 0, cached_votes_ = 0;
    bool filter_ground_ = true, dirty_ = false, replay_required_ = false;
    int64_t last_stamp_ = -1;
    UpdateStats update_stats_;
    RebuildStats rebuild_stats_;
    OccupancyScanArchive archive_;
    std::deque<size_t> resident_;
    std::deque<PendingScan, Eigen::aligned_allocator<PendingScan>> pending_;
    std::deque<RecentDepthView> recent_depth_views_;
    std::vector<Scan, Eigen::aligned_allocator<Scan>> scans_;
    std::vector<float> odds_;
    std::vector<uint8_t> observed_, cell_votes_, endpoint_votes_;
    std::vector<size_t> touched_, endpoint_cells_;
};
}  // namespace myslam
