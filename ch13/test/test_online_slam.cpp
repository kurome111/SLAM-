#include <gtest/gtest.h>
#include <cstdio>
#include <fstream>
#include <opencv2/imgproc.hpp>
#include <opencv2/core/utils/filesystem.hpp>
#include <unistd.h>

#include "myslam/config.h"
#include "myslam/visual_odometry.h"

using namespace myslam;

class OnlineSlam : public ::testing::Test {
 protected:
    void SetUp() override {
        Config::ClearOverrides();
        for (const auto* key : {"enable_viewer", "enable_loop_closing",
                                "enable_relocalization", "enable_dense_mapping"}) {
            Config::SetOverride(key, "0");
        }
        left = std::make_shared<Camera>(277.128, 277.128, 159.5, 119.5, .1, SE3());
        right = std::make_shared<Camera>(277.128, 277.128, 159.5, 119.5,
            .1, SE3(SO3(), Vec3(-.1, 0, 0)));
    }
    void TearDown() override { Config::ClearOverrides(); }
    Camera::Ptr left, right;
};

TEST_F(OnlineSlam, HistoricalNonKeyframeFollowsReferenceCorrection) {
    VisualOdometry slam(MYSLAM_TEST_CONFIG);
    ASSERT_TRUE(slam.InitOnline(left, right));
    cv::Mat image(240, 320, CV_8UC1);
    cv::RNG rng(7);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(3, 3), .6);
    cv::Mat shifted = cv::Mat::zeros(image.size(), image.type());
    image(cv::Rect(6, 0, 314, 240)).copyTo(shifted(cv::Rect(0, 0, 314, 240)));
    ASSERT_TRUE(slam.AddStereoFrame(1.0, image, shifted));
    ASSERT_EQ(slam.GetFrontendStatus(), FrontendStatus::TRACKING_GOOD);
    ASSERT_TRUE(slam.AddStereoFrame(1.05, image, shifted));
    ASSERT_NE(slam.GetFrontendStatus(), FrontendStatus::LOST);
    ASSERT_FALSE(slam.GetCurrentFrame()->is_keyframe_);
    slam.Shutdown(false);
    const auto before = slam.GetTrajectory();
    ASSERT_EQ(before.size(), 2u);
    const auto keyframes = slam.GetMap()->GetAllKeyFrames();
    ASSERT_EQ(keyframes.size(), 1u);
    const SE3 correction(SO3::exp(Vec3(.1, -.05, .2)), Vec3(2, 3, .5));
    auto reference = keyframes.begin()->second;
    reference->SetPose(reference->Pose() * correction.inverse());
    const auto after = slam.GetTrajectory();
    ASSERT_EQ(after.size(), before.size());
    for (size_t i = 0; i < after.size(); ++i) {
        EXPECT_LT((after[i].T_w_c.inverse() * correction * before[i].T_w_c)
                      .log().norm(), 1e-8);
    }
}

TEST_F(OnlineSlam, CreatesNestedOutputDirectoryWithoutLoopOptimization) {
    char root[] = "/tmp/myslam-nested-output-XXXXXX";
    ASSERT_NE(mkdtemp(root), nullptr);
    const std::string output = std::string(root) + "/nested/results";
    Config::SetOverride("output_dir", output);
    {
        VisualOdometry slam(MYSLAM_TEST_CONFIG);
        ASSERT_TRUE(slam.InitOnline(left, right));
        slam.Shutdown(true);
    }
    for (const auto* name : {"trajectory.txt", "keyframe_trajectory.txt",
                             "tracking.csv", "statistics.txt", "map.ply"}) {
        EXPECT_TRUE(cv::utils::fs::exists(output + "/" + name));
        std::remove((output + "/" + name).c_str());
    }
    rmdir(output.c_str());
    rmdir((std::string(root) + "/nested").c_str());
    rmdir(root);
}

TEST_F(OnlineSlam, TrackingSurvivesMapCorrectionAfterNonKeyframe) {
    VisualOdometry slam(MYSLAM_TEST_CONFIG);
    ASSERT_TRUE(slam.InitOnline(left, right));
    cv::Mat image(240, 320, CV_8UC1);
    cv::RNG rng(7);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(3, 3), .6);
    cv::Mat shifted = cv::Mat::zeros(image.size(), image.type());
    image(cv::Rect(6, 0, 314, 240)).copyTo(shifted(cv::Rect(0, 0, 314, 240)));
    ASSERT_TRUE(slam.AddStereoFrame(1.0, image, shifted));
    ASSERT_EQ(slam.GetFrontendStatus(), FrontendStatus::TRACKING_GOOD);
    ASSERT_TRUE(slam.AddStereoFrame(1.05, image, shifted));
    ASSERT_FALSE(slam.GetCurrentFrame()->is_keyframe_);
    const auto before = slam.GetTrajectory();
    ASSERT_EQ(before.size(), 2u);
    const SE3 correction(SO3::exp(Vec3(.1, -.05, .2)), Vec3(2, 3, .5));
    {
        // Reproduce a backend correction between image callbacks. The backend
        // changes keyframes and landmarks, while the last non-keyframe stays
        // outside the optimized map. The camera itself has not moved.
        auto map = slam.GetMap();
        std::unique_lock<std::mutex> lock(map->UpdateMutex());
        for (const auto& item : map->GetAllKeyFrames()) {
            item.second->SetPose(item.second->Pose() * correction.inverse());
        }
        for (const auto& item : map->GetAllMapPoints()) {
            item.second->SetPos(correction * item.second->Pos());
        }
    }
    ASSERT_TRUE(slam.AddStereoFrame(1.1, image, shifted));
    EXPECT_EQ(slam.GetFrontendStatus(), FrontendStatus::TRACKING_GOOD);
    const SE3 expected = correction * before.back().T_w_c;
    EXPECT_LT((slam.GetCurrentFrame()->Pose() * expected).log().norm(), .01);
    slam.Shutdown(false);
}

TEST_F(OnlineSlam, WheelFusionSeedsLargeMotionAndRequiresTimestampedOdometry) {
    Config::SetOverride("odometry.enabled", "1");
    Config::SetOverride("odometry.planar", "1");
    VisualOdometry slam(MYSLAM_TEST_CONFIG);
    ASSERT_TRUE(slam.InitOnline(left, right));
    cv::Mat original(240, 320, CV_8UC1);
    cv::RNG rng(7);
    rng.fill(original, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(original, original, cv::Size(3, 3), .6);
    const auto image_at = [&](int shift) {
        cv::Mat result = cv::Mat::zeros(original.size(), original.type());
        original(cv::Rect(shift, 0, 320 - shift, 240)).copyTo(
            result(cv::Rect(0, 0, 320 - shift, 240)));
        return result;
    };
    const auto initial_left = image_at(0), initial_right = image_at(6);
    const SE3 initial_odom;
    EXPECT_FALSE(slam.AddStereoFrame(.9, initial_left, initial_right));
    EXPECT_TRUE(slam.GetTrajectory().empty());
    ASSERT_TRUE(slam.AddStereoFrame(1., initial_left, initial_right, &initial_odom));
    ASSERT_EQ(slam.GetFrontendStatus(), FrontendStatus::TRACKING_GOOD);
    ASSERT_TRUE(slam.AddStereoFrame(1.05, initial_left, initial_right, &initial_odom));
    // Disparity is 6 pixels. A 40-pixel image shift corresponds to 40*b/6 m.
    const SE3 moved_odom(SO3(), Vec3(40. * .1 / 6., 0, 0));
    ASSERT_TRUE(slam.AddStereoFrame(1.1, image_at(40), image_at(46), &moved_odom));
    EXPECT_EQ(slam.GetFrontendStatus(), FrontendStatus::TRACKING_GOOD);
    EXPECT_LT((slam.GetCurrentFrame()->Pose() * moved_odom).log().norm(), .02);
    slam.Shutdown(false);
}
