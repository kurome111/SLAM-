#include <gtest/gtest.h>
#include <limits>
#include "myslam/keyframe_policy.h"

TEST(KeyframePolicy, ReplenishesBeforeRecordedTrackingLoss) {
    // Recorded frames after keyframe 767. The old six-frame cooldown denied
    // insertion at 769..772, then frame 773 became LOST with just 20 inliers.
    const int inliers[] = {45, 34, 34, 26, 22, 20};
    int first_early = 0;
    for (unsigned long gap = 1; gap <= 6; ++gap) {
        if (myslam::NeedsEmergencyKeyframe(gap, inliers[gap - 1], 50, 20,
                                          0.0, 0.045 * gap, 0.2, 0.15)) {
            first_early = static_cast<int>(gap);
            break;
        }
    }
    EXPECT_EQ(first_early, 2);
}

TEST(KeyframePolicy, DoesNotPromoteLostOrStationaryFrames) {
    EXPECT_FALSE(myslam::NeedsEmergencyKeyframe(6, 20, 50, 20, 0.2, 0.3, 0.2, 0.15));
    EXPECT_FALSE(myslam::NeedsEmergencyKeyframe(2, 30, 50, 20, 0.001, 0.001, 0.2, 0.15));
    EXPECT_FALSE(myslam::NeedsEmergencyKeyframe(1, 30, 50, 20, 0.2, 0.3, 0.2, 0.15));
    EXPECT_FALSE(myslam::NeedsEmergencyKeyframe(2, 55, 50, 20, 0.2, 0.3, 0.2, 0.15));
    EXPECT_FALSE(myslam::NeedsEmergencyKeyframe(2, 30, 50, 20,
        std::numeric_limits<double>::quiet_NaN(), 0.3, 0.2, 0.15));
}
