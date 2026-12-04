#include <gtest/gtest.h>
#include <limits>
#include <random>
#include "myslam/occupancy_history.h"
#include "occupancy_reference.h"

using myslam::OccupancyHistory;
namespace ref = occupancy_reference;
namespace {
Eigen::Isometry3d Pose(double x, double y, double yaw = 0) {
    auto pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(x, y, 0);
    pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return pose;
}
ref::Config SmallMap() { return {1, 12, 12, 0, 0, .1, 1.5, false}; }
void ExpectGrid(const ref::Config& config, const std::vector<ref::Scan>& scans,
                const std::vector<int8_t>& actual) {
    const auto expected = ref::Rebuild(config, scans);
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t i = 0; i < actual.size(); ++i)
        ASSERT_EQ(static_cast<int>(actual[i]), static_cast<int>(expected[i]))
            << "cell=" << i << " x=" << i % config.width << " y=" << i / config.width;
}
}  // namespace

TEST(OccupancyHistory, LoopCorrectionRemovesOldWallAndMovesHistoricalScan) {
    OccupancyHistory map(1.0, 10, 10, 0, 0, .1, 1.5);
    map.Add(1000000000, {{2, 0, .5}});
    std::vector<int8_t> grid;
    EXPECT_FALSE(map.Rebuild(grid));
    OccupancyHistory::Poses poses{{1000000000, Pose(1.5, 1.5)}};
    map.UpdatePoses(poses);
    EXPECT_EQ(map.update_stats().new_scans, 1u);
    EXPECT_EQ(map.update_stats().corrected_scans, 0u);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
    EXPECT_EQ(grid[13], 100);
    poses[1000000000] = Pose(5.5, 3.5, M_PI / 2);
    map.UpdatePoses(poses);
    EXPECT_EQ(map.update_stats().new_scans, 0u);
    EXPECT_EQ(map.update_stats().corrected_scans, 1u);
    EXPECT_GT(map.update_stats().max_translation_m, 4.0);
    EXPECT_NEAR(map.update_stats().max_rotation_rad, M_PI / 2, 1e-9);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
    EXPECT_FALSE(map.rebuild_stats().incremental);
    EXPECT_EQ(grid[13], -1);
    EXPECT_EQ(grid[55], 100);
    EXPECT_FALSE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 0u);
    map.UpdatePoses(poses);
    EXPECT_EQ(map.update_stats().corrected_scans, 0u);
    EXPECT_EQ(map.update_stats().new_scans, 0u);
    EXPECT_FALSE(map.Rebuild(grid));
}

TEST(OccupancyHistory, RejectsAdjacentFrameAndAcceptsTimestampRoundoff) {
    OccupancyHistory map(1, 10, 10, 0, 0, .1, 1.5);
    map.Add(1000000000, {{2, 0, .5}});
    OccupancyHistory::Poses poses{{1050000000, Pose(0, 0)}};
    map.UpdatePoses(poses);
    EXPECT_EQ(map.size(), 0u);
    poses[1000000001] = Pose(0, 0);
    map.UpdatePoses(poses);
    EXPECT_EQ(map.size(), 1u);
}

TEST(OccupancyHistory, CeilingCannotClearWallAndPendingMemoryIsBounded) {
    OccupancyHistory map(1, 10, 10, 0, 0, .1, 1.5);
    map.Add(1, {{2.5, .5, .5}, {4.5, .5, 2.0}, {4.5, .5, .5}});
    map.UpdatePoses({{1, Pose(0, 0)}});
    std::vector<int8_t> grid;
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(grid[2], 100);
    for (int i = 2; i < 100; ++i) map.Add(i, {{2.5, .5, .5}});
    EXPECT_EQ(map.pending(), 60u);
    EXPECT_EQ(map.dropped(), 38u);
}

TEST(OccupancyHistory, ResidentBudgetDoesNotStopNewScansOrDiscardOldWalls) {
    const auto config = SmallMap();
    OccupancyHistory map(1, 12, 12, 0, 0, .1, 1.5, 2, false);
    OccupancyHistory::Poses poses;
    std::vector<ref::Scan> scans;
    std::vector<int8_t> grid;
    for (int i = 0; i < 6; ++i) {
        const int64_t stamp = (i + 1) * 1000000000LL;
        scans.push_back({stamp, {{2, 0, .5}}, Pose(.5, .5 + i)});
        poses[stamp] = scans.back().pose;
        map.Add(stamp, scans.back().points);
        map.UpdatePoses(poses);
        EXPECT_EQ(map.update_stats().new_scans, 1u);
        ASSERT_TRUE(map.Rebuild(grid));
        EXPECT_TRUE(map.rebuild_stats().incremental);
        EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
        EXPECT_EQ(map.rebuild_stats().replayed_scans, 0u);
        ExpectGrid(config, scans, grid);
    }
    EXPECT_EQ(map.size(), 6u);
    EXPECT_EQ(map.dropped(), 0u);
    EXPECT_LE(map.resident_scans(), 2u);
    EXPECT_EQ(map.archived_scans(), 6u - map.resident_scans());
    EXPECT_GT(map.archive_bytes(), 0u);
    EXPECT_EQ(grid[2], 100);
    EXPECT_EQ(grid[5 * 12 + 2], 100);
    scans.front().pose = Pose(.5, 8.5, M_PI / 2);
    poses[scans.front().stamp] = scans.front().pose;
    map.UpdatePoses(poses);
    EXPECT_EQ(map.update_stats().corrected_scans, 1u);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_FALSE(map.rebuild_stats().incremental);
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
    EXPECT_EQ(map.rebuild_stats().replayed_scans, scans.size());
    EXPECT_EQ(grid[2], -1);
    EXPECT_EQ(grid[10 * 12], 100);
    ExpectGrid(config, scans, grid);
}

TEST(OccupancyHistory, BatchCorrectionAndAppendReuseAllUnchangedContributions) {
    const auto config = SmallMap();
    OccupancyHistory map(1, 12, 12, 0, 0, .1, 1.5, 2, false);
    OccupancyHistory::Poses poses;
    std::vector<ref::Scan> scans;
    for (int i = 0; i < 5; ++i) {
        const int64_t stamp = (i + 1) * 1000000000LL;
        scans.push_back({stamp, {{2, 0, .5}, {4, 0, 0}}, Pose(.5, 1.5 + i)});
        poses[stamp] = scans.back().pose;
        map.Add(stamp, scans.back().points);
    }
    map.UpdatePoses(poses);
    std::vector<int8_t> grid;
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 5u);
    for (const int index : {0, 2, 4}) {
        scans[index].pose = Pose(6.5, 1.5 + index, M_PI / 2);
        poses[scans[index].stamp] = scans[index].pose;
    }
    scans.push_back({6000000000LL, {{2, 0, .5}}, Pose(7.5, 7.5)});
    poses[scans.back().stamp] = scans.back().pose;
    map.Add(scans.back().stamp, scans.back().points);
    map.UpdatePoses(poses);
    EXPECT_EQ(map.update_stats().new_scans, 1u);
    EXPECT_EQ(map.update_stats().corrected_scans, 3u);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 4u);
    EXPECT_EQ(map.rebuild_stats().replayed_scans, scans.size());
    ExpectGrid(config, scans, grid);
    map.UpdatePoses(poses);
    EXPECT_FALSE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 0u);
}

TEST(OccupancyHistory, CorrectionOutsideMapAndEmptyContributionRemoveOldVotes) {
    const auto config = SmallMap();
    OccupancyHistory map(1, 12, 12, 0, 0, .1, 1.5, 1, false);
    std::vector<ref::Scan> scans{{1, {{2, 0, .5}}, Pose(.5, .5)},
        {2, {{2, 0, 2.5}, {2, 0, -.1}}, Pose(.5, 2.5)}};
    OccupancyHistory::Poses poses;
    for (const auto& scan : scans) {
        map.Add(scan.stamp, scan.points);
        poses[scan.stamp] = scan.pose;
    }
    map.UpdatePoses(poses);
    std::vector<int8_t> grid;
    ASSERT_TRUE(map.Rebuild(grid));
    ExpectGrid(config, scans, grid);
    scans.front().pose = Pose(-2, -2);
    poses[1] = scans.front().pose;
    map.UpdatePoses(poses);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
    ExpectGrid(config, scans, grid);
    EXPECT_TRUE(std::all_of(grid.begin(), grid.end(), [](int8_t p) { return p == -1; }));
    scans.front().pose = Pose(.5, 3.5);
    poses[1] = scans.front().pose;
    map.UpdatePoses(poses);
    ASSERT_TRUE(map.Rebuild(grid));
    ExpectGrid(config, scans, grid);
    EXPECT_EQ(grid[3 * 12 + 2], 100);
}

TEST(OccupancyHistory, SmallCorrectionsAccumulateAgainstLastProjectedPose) {
    OccupancyHistory map(1, 12, 12, 0, 0, .1, 1.5, 1, false);
    auto pose = Pose(.5, .5);
    map.Add(1, {{2, 0, .5}});
    map.UpdatePoses({{1, pose}});
    std::vector<int8_t> grid;
    ASSERT_TRUE(map.Rebuild(grid));
    pose.translation().x() += .003;
    map.UpdatePoses({{1, pose}});
    EXPECT_EQ(map.update_stats().corrected_scans, 0u);
    EXPECT_FALSE(map.Rebuild(grid));
    pose.translation().x() += .003;
    map.UpdatePoses({{1, pose}});
    EXPECT_EQ(map.update_stats().corrected_scans, 1u);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
    auto rotated = pose;
    rotated.linear() = Eigen::AngleAxisd(.0006, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    map.UpdatePoses({{1, rotated}});
    EXPECT_FALSE(map.Rebuild(grid));
    rotated.linear() = Eigen::AngleAxisd(.0012, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    map.UpdatePoses({{1, rotated}});
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
}

TEST(OccupancyHistory, OrderedSaturationAndOccupiedPriorityMatchReference) {
    const auto config = SmallMap();
    OccupancyHistory map(1, 12, 12, 0, 0, .1, 1.5, 2, false);
    OccupancyHistory::Poses poses;
    std::vector<ref::Scan> scans;
    std::vector<int8_t> grid;
    // Occupied saturation followed by free saturation makes subtracting old
    // contributions incorrect. The final scan also checks occupied priority.
    for (int i = 0; i < 36; ++i) {
        const auto pose = Pose(.5 + .1 * i, 1.5);
        const bool occupied = i < 10 || i >= 33;
        const Eigen::Vector3d endpoint(occupied ? 4.5 : 8.5, 1.5, occupied ? .5 : 0);
        OccupancyHistory::Points points{(pose.inverse() * endpoint).cast<float>()};
        if (i >= 33) points.push_back((pose.inverse() * Eigen::Vector3d(8.5, 1.5, 0)).cast<float>());
        const int64_t stamp = i + 1;
        scans.push_back({stamp, points, pose});
        poses[stamp] = pose;
        map.Add(stamp, points);
        map.UpdatePoses(poses);
        ASSERT_TRUE(map.Rebuild(grid));
        ExpectGrid(config, scans, grid);
    }
    EXPECT_EQ(grid[1 * 12 + 4], 50);
    scans.front().pose.translation().y() += 2;
    poses[1] = scans.front().pose;
    map.UpdatePoses(poses);
    ASSERT_TRUE(map.Rebuild(grid));
    ExpectGrid(config, scans, grid);
    EXPECT_EQ(grid[1 * 12 + 4], 50);  // Removing a saturated early vote changes nothing.
}

TEST(OccupancyHistory, DeterministicRandomRaysGroundAndLoopCorrectionsMatchReference) {
    ref::Config config{.1, 100, 100, -5, -5, .08, 1.4, true};
    OccupancyHistory map(.1, 100, 100, -5, -5, .08, 1.4, 3, true);
    std::mt19937 rng(227);
    std::uniform_real_distribution<float> xy(-2.5f, 2.5f), z(-.12f, 1.6f);
    OccupancyHistory::Poses poses;
    std::vector<ref::Scan> scans;
    std::vector<int8_t> grid;
    for (int i = 0; i < 24; ++i) {
        const auto pose = Pose(-1.8 + .15 * i, -.8 + .1 * (i % 3), .04 * i);
        OccupancyHistory::Points points;
        for (int p = 0; p < 90; ++p) points.emplace_back(xy(rng), xy(rng), p < 40 ? 0.f : z(rng));
        points.emplace_back(std::numeric_limits<float>::quiet_NaN(), 0, .5);
        points.emplace_back(100, 100, .5);
        scans.push_back({i + 1, points, pose});
        poses[i + 1] = pose;
        map.Add(i + 1, std::move(points));
        map.UpdatePoses(poses);
        ASSERT_TRUE(map.Rebuild(grid));
        EXPECT_EQ(map.rebuild_stats().projected_scans, 1u);
        ExpectGrid(config, scans, grid);
    }
    for (size_t i = 0; i < scans.size(); i += 4) {
        scans[i].pose.translation() += Eigen::Vector3d(.17, -.11, .015);
        scans[i].pose.linear() = Eigen::AngleAxisd(.07, Eigen::Vector3d::UnitZ()).toRotationMatrix() * scans[i].pose.linear();
        poses[scans[i].stamp] = scans[i].pose;
    }
    map.UpdatePoses(poses);
    ASSERT_TRUE(map.Rebuild(grid));
    EXPECT_EQ(map.rebuild_stats().projected_scans, 6u);
    EXPECT_EQ(map.rebuild_stats().replayed_scans, scans.size());
    ExpectGrid(config, scans, grid);
    EXPECT_EQ(map.size(), scans.size());
    EXPECT_EQ(map.dropped(), 0u);
}
