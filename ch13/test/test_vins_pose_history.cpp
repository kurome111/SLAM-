#include <gtest/gtest.h>
#include "myslam/vins_pose_history.h"

using History = myslam::VinsPoseHistory;

static History::Pose Pose(double x, double yaw = 0) {
    auto p = History::Pose::Identity();
    p.translation().x() = x;
    p.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
}

TEST(VinsPoseHistory, InterpolatesImageTimeWithoutExtrapolatingOrBridgingGaps) {
    History history;
    history.AddRaw(1000000000, Pose(0));
    history.AddRaw(1100000000, Pose(1, M_PI / 2));
    History::Pose p;
    ASSERT_TRUE(history.At(1050000000, p));
    EXPECT_NEAR(p.translation().x(), .5, 1e-12);
    EXPECT_NEAR(Eigen::AngleAxisd(p.rotation()).angle(), M_PI / 4, 1e-12);
    EXPECT_FALSE(history.At(900000000, p));
    EXPECT_FALSE(history.At(1200000000, p));
    history.AddRaw(2000000000, Pose(5));
    EXPECT_FALSE(history.At(1500000000, p));
}

TEST(VinsPoseHistory, RebuildsPastImagePosesAfterOfficialLoopCorrection) {
    History history;
    history.AddRaw(1000000000, Pose(0));
    history.AddRaw(1100000000, Pose(1));
    History::Poses optimized{{1000000000, Pose(0)}, {1100000000, Pose(2, M_PI / 2)}};
    // Optimized topic may arrive before the corresponding keyframe topic.
    history.SetOptimized(optimized);
    EXPECT_EQ(history.corrections(), 0u);
    history.AddKeyframe(1000000000, Pose(0));
    history.AddKeyframe(1100000000, Pose(1));
    EXPECT_EQ(history.corrections(), 2u);
    History::Pose p;
    ASSERT_TRUE(history.At(1100000000, p));
    EXPECT_NEAR((p.matrix() - optimized.rbegin()->second.matrix()).norm(), 0, 1e-12);
    ASSERT_TRUE(history.At(1050000000, p));
    // Half of the correction is applied to the intermediate image, not
    // merely to newly arriving images after the loop event.
    const auto expected = History::Interpolate(Pose(0),
        optimized.rbegin()->second * Pose(1).inverse(), .5) * Pose(.5);
    EXPECT_NEAR((p.matrix() - expected.matrix()).norm(), 0, 1e-12);
    optimized[1100000000] = Pose(1.5);
    history.SetOptimized(optimized);
    ASSERT_TRUE(history.At(1100000000, p));
    EXPECT_NEAR(p.translation().x(), 1.5, 1e-12);
}
