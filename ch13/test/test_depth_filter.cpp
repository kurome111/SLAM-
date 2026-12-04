#include <gtest/gtest.h>
#include "myslam/ground_filter.h"
#include "myslam/stereo_depth_filter.h"
#include "myslam/occupancy_history.h"

TEST(DepthFilter, ReverseMatchAndOcclusionBoundary) {
    cv::Mat left(10, 40, CV_16SC1, cv::Scalar(8 * 16));
    cv::Mat reverse = left.clone();
    EXPECT_TRUE(myslam::ReliableDisparity(left, reverse, 20, 5, 1));
    reverse.at<int16_t>(5, 27) = 11 * 16;
    EXPECT_FALSE(myslam::ReliableDisparity(left, reverse, 20, 5, 1));
    reverse.at<int16_t>(5, 27) = -16;
    EXPECT_FALSE(myslam::ReliableDisparity(left, reverse, 20, 5, 1));
    reverse.at<int16_t>(5, 27) = 8 * 16;
    left.at<int16_t>(6, 20) = 20 * 16;
    EXPECT_FALSE(myslam::ReliableDisparity(left, reverse, 20, 5, 1));
    EXPECT_FALSE(myslam::ReliableDisparity(left, reverse, 2, 5, 1));
}

TEST(GroundFilter, TiltedFloorRemovedButLowObstacleSurvives) {
    std::vector<Eigen::Vector3d> points;
    myslam::OccupancyHistory::Points local;
    for (int x = 0; x < 20; ++x)
        for (int y = 0; y < 20; ++y) {
            Eigen::Vector3d p(.1 + x * .1, .1 + y * .1, .02 + .05 * x * .1);
            points.push_back(p);
            local.push_back(p.cast<float>());
        }
    auto plane = myslam::EstimateGround(points);
    ASSERT_TRUE(plane.fitted);
    for (const auto& p : points) EXPECT_LT(std::abs(plane.Height(p)), .03);
    // An obstacle 12 cm above the floor must not disappear.
    Eigen::Vector3d obstacle(2.5, 2.5, .02 + .05 * 2.4 + .12);
    EXPECT_GT(plane.Height(obstacle), .08);
    local.push_back(obstacle.cast<float>());
    myslam::OccupancyHistory history(.1, 40, 40, 0, 0, .08, 1.5);
    history.Add(1, local);
    history.UpdatePoses({{1, Eigen::Isometry3d::Identity()}});
    std::vector<int8_t> grid;
    ASSERT_TRUE(history.Rebuild(grid));
    int occupied = 0;
    for (auto cell : grid) if (cell == 100) ++occupied;
    EXPECT_EQ(occupied, 1);
}

TEST(GroundFilter, DoesNotFitWallTableOrTinyPatch) {
    std::vector<Eigen::Vector3d> wall, table, patch;
    for (int i = 0; i < 20; ++i)
        for (int j = 0; j < 20; ++j) {
            wall.emplace_back(1, i * .1, j * .01);
            table.emplace_back(i * .1, j * .1, .5);
            patch.emplace_back(i * .001, j * .001, 0);
        }
    EXPECT_FALSE(myslam::EstimateGround(wall).fitted);
    EXPECT_FALSE(myslam::EstimateGround(table).fitted);
    EXPECT_FALSE(myslam::EstimateGround(patch).fitted);
    EXPECT_FALSE(myslam::EstimateGround({}).fitted);
}

TEST(DepthFilter, BoundarySupportRetainsOneSurfaceAndRejectsIsolatedMatch) {
    using myslam::DisparitySupport;
    cv::Mat left(15, 80, CV_16SC1, cv::Scalar(5 * 16));
    left.colRange(0, 43).setTo(20 * 16);
    cv::Mat reverse(15, 80, CV_16SC1, cv::Scalar(20 * 16));
    ASSERT_TRUE(myslam::ConsistentStereoMatch(left, reverse, 42, 8, 1));
    EXPECT_FALSE(myslam::ReliableDisparity(left, reverse, 42, 8, 1));
    EXPECT_EQ(myslam::LocalDisparitySupport(left, 42, 8, 1), DisparitySupport::Boundary);
    EXPECT_EQ(myslam::LocalDisparitySupport(left, 40, 8, 1), DisparitySupport::Smooth);

    left.at<int16_t>(8, 48) = 20 * 16;
    ASSERT_TRUE(myslam::ConsistentStereoMatch(left, reverse, 48, 8, 1));
    EXPECT_EQ(myslam::LocalDisparitySupport(left, 48, 8, 1), DisparitySupport::Invalid);
    reverse.at<int16_t>(8, 79 - (42 - 20)) = 5 * 16;
    EXPECT_FALSE(myslam::ConsistentStereoMatch(left, reverse, 42, 8, 1));
}

namespace {
std::unique_ptr<myslam::StereoDepthEvidence> MakeDepthEvidence(int disparity = 5) {
    return std::unique_ptr<myslam::StereoDepthEvidence>(new myslam::StereoDepthEvidence{
        cv::Mat(40, 80, CV_16SC1, cv::Scalar(disparity * 16)),
        cv::Mat(40, 80, CV_16SC1, cv::Scalar(disparity * 16)),
        100, 100, 40, 20, 10, 0.3, 5.0, 1.0, 0.25});
}
}  // namespace

TEST(DepthFilter, ReprojectionRequiresDepthAgreementAndLateralViewpoint) {
    const Eigen::Vector3d point(0, 0, 2);
    const auto reference = MakeDepthEvidence();
    EXPECT_TRUE(myslam::SupportsReprojectedDepth(*reference, point, {0.2, 0, 0}));
    EXPECT_FALSE(myslam::SupportsReprojectedDepth(*reference, point, {0, 0, 0}));
    EXPECT_FALSE(myslam::SupportsReprojectedDepth(*reference, point, {0, 0, 0.2}));
    EXPECT_FALSE(myslam::SupportsReprojectedDepth(*MakeDepthEvidence(10), point, {0.2, 0, 0}));
    EXPECT_FALSE(myslam::SupportsReprojectedDepth(*reference, {2, 0, 2}, {0.2, 0, 0}));
}

TEST(OccupancyDepthConfirmation, CandidateCastsNoVotesUntilMatchedAndReprojectsAfterLoop) {
    myslam::OccupancyHistory history(0.1, 50, 20, 0, 0, 0.08, 1.5, 1, false);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = Eigen::AngleAxisd(std::acos(0.0), Eigen::Vector3d::UnitY()).toRotationMatrix();
    pose.translation() = Eigen::Vector3d(0.15, 0.35, 0.35);
    myslam::OccupancyHistory::Poses poses{{1, pose}};
    const myslam::OccupancyHistory::Points candidate{{0, 0, 2}};
    history.Add(1, {}, candidate, MakeDepthEvidence());
    history.UpdatePoses(poses);
    std::vector<int8_t> grid;
    EXPECT_FALSE(history.Rebuild(grid));
    EXPECT_EQ(history.size(), 0U);

    poses[2] = pose;
    history.Add(2, {}, candidate, MakeDepthEvidence());
    history.UpdatePoses(poses);
    EXPECT_FALSE(history.Rebuild(grid));

    pose.translation().y() += 0.2;
    poses[3] = pose;
    history.Add(3, {}, candidate, MakeDepthEvidence());
    history.UpdatePoses(poses);
    EXPECT_EQ(history.update_stats().confirmed_depth_points, 1U);
    ASSERT_TRUE(history.Rebuild(grid));
    EXPECT_EQ(grid[5 * 50 + 21], 100);
    EXPECT_EQ(grid[3 * 50 + 21], -1);
    EXPECT_EQ(grid[3 * 50 + 10], -1);

    poses[3].translation().x() += 0.2;
    history.UpdatePoses(poses);
    ASSERT_TRUE(history.Rebuild(grid));
    EXPECT_NE(grid[5 * 50 + 21], 100);
    EXPECT_EQ(grid[5 * 50 + 23], 100);
}
