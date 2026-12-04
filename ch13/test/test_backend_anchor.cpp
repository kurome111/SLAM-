#include <gtest/gtest.h>
#include <fstream>
#include <sstream>
#include <cstdlib>
#include <cstdio>
#include <unistd.h>

#include "myslam/backend.h"
#include "myslam/config.h"
#include "myslam/feature.h"
#include "myslam/mappoint.h"
#include "myslam/g2o_types.h"

// A stereo pair constrains depth but cannot choose the world coordinate frame.
// BA must refine its landmarks without moving its sole reference keyframe.
TEST(Backend, SingleKeyframeKeepsWorldFrame) {
    using namespace myslam;
    Config::ClearOverrides();
    Config::SetOverride("backend.run_global_ba", "0");
    Config::SetOverride("backend.global_ba_max_keyframes", "400");
    Config::SetOverride("backend.pose_graph_huber_delta", "3.0");
    Config::SetOverride("map.landmark_culling_age", "6");
    auto map = std::make_shared<Map>();
    auto left = std::make_shared<Camera>(277.128, 277.128, 160, 120,
                                         0.1, SE3());
    auto right = std::make_shared<Camera>(277.128, 277.128, 160, 120,
        0.1, SE3(SO3(), Vec3(-0.1, 0, 0)));
    auto frame = Frame::CreateFrame();
    const SE3 reference(SO3::exp(Vec3(0.03, -0.02, 0.01)),
                        Vec3(0.2, -0.1, 0.3));
    frame->SetPose(reference);
    frame->SetKeyFrame();
    map->InsertKeyFrame(frame);
    std::vector<std::pair<MapPoint::Ptr, Vec3>> expected;
    for (int y = -2; y <= 2; ++y) {
        for (int x = -3; x <= 3; ++x) {
            const Vec3 truth = reference.inverse() *
                Vec3(x * 0.15, y * 0.12, 2.5 + 0.1 * (x + 3));
            auto point = MapPoint::CreateNewMappoint();
            point->SetPos(truth + Vec3(0.015, -0.01, 0.025));
            for (bool is_left : {true, false}) {
                const Vec2 pixel = (is_left ? left : right)->world2pixel(
                    truth, reference);
                auto feature = std::make_shared<Feature>(frame,
                    cv::KeyPoint(pixel.x(), pixel.y(), 7));
                feature->is_on_left_image_ = is_left;
                feature->map_point_ = point;
                point->AddObservation(feature);
                (is_left ? frame->features_left_ : frame->features_right_)
                    .push_back(feature);
            }
            map->InsertMapPoint(point);
            expected.emplace_back(point, truth);
        }
    }
    Backend backend;
    backend.SetMap(map);
    backend.SetCameras(left, right);
    backend.UpdateMap();
    backend.Stop();  // Drains pending BA and joins the worker before assertions.
    EXPECT_LT((frame->Pose() * reference.inverse()).log().norm(), 1e-10);
    for (const auto& item : expected) {
        EXPECT_TRUE(item.first->Pos().allFinite());
        EXPECT_LT((item.first->Pos() - item.second).norm(), 1e-3);
    }
    Config::ClearOverrides();
}

TEST(Backend, WheelPoseGraphCorrectsVerticalDrift) {
    using namespace myslam;
    Config::ClearOverrides();
    Config::SetOverride("backend.run_global_ba", "0");
    Config::SetOverride("backend.global_ba_max_keyframes", "400");
    Config::SetOverride("backend.pose_graph_huber_delta", "3.0");
    Config::SetOverride("map.landmark_culling_age", "6");
    Config::SetOverride("odometry.enabled", "1");
    Config::SetOverride("odometry.planar", "1");
    Config::SetOverride("output_dir", "");
    // Exercise both a conventional frame and the actual forward-facing optical
    // frame: vertical in the latter is -Y, not the optical depth axis Z.
    for (const SO3& camera_rotation :
         {SO3(), SO3(Eigen::Quaterniond(.5, -.5, .5, -.5))}) {
        auto map = std::make_shared<Map>();
        std::vector<Frame::Ptr> frames;
        std::vector<SE3> expected_poses;
        const SE3 first_odom(camera_rotation, Vec3(0, 0, .21));
        for (int i = 0; i < 3; ++i) {
            auto frame = Frame::CreateFrame();
            frame->has_wheel_odometry_ = true;
            frame->T_odom_camera_ = SE3(camera_rotation, Vec3(i, 0, .21));
            const SE3 expected = first_odom.inverse() * frame->T_odom_camera_;
            const SE3 drift(SO3::exp(Vec3(.08 * i, -.04 * i, 0)),
                            camera_rotation.inverse() * Vec3(.15 * i, 0, .3 * i));
            frame->SetPose(drift * expected.inverse());
            expected_poses.push_back(expected);
            frame->time_stamp_ = i;
            frame->SetKeyFrame();
            map->InsertKeyFrame(frame);
            frames.push_back(frame);
        }
        {
            Backend backend;
            backend.SetMap(map);
            backend.AddLoopConstraint(frames.front(), frames.back(),
                expected_poses.back().inverse(), 40, {});
            backend.Stop();
        }
        for (size_t i = 0; i < frames.size(); ++i) {
            EXPECT_LT((frames[i]->Pose() * expected_poses[i]).log().norm(), 1e-3);
        }
    }
    Config::ClearOverrides();
}

TEST(Backend, LoopCorrectionExportsBeforeGraphAndFinalSnapshots) {
    using namespace myslam;
    Config::ClearOverrides();
    Config::SetOverride("backend.run_global_ba", "0");
    Config::SetOverride("backend.global_ba_max_keyframes", "400");
    Config::SetOverride("backend.pose_graph_huber_delta", "3.0");
    Config::SetOverride("map.landmark_culling_age", "6");
    char directory[] = "/tmp/myslam-backend-diagnostics-XXXXXX";
    ASSERT_NE(mkdtemp(directory), nullptr);
    Config::SetOverride("output_dir", directory);
    auto map = std::make_shared<Map>();
    std::vector<Frame::Ptr> frames;
    for (int i = 0; i < 3; ++i) {
        auto frame = Frame::CreateFrame();
        frame->SetPose(SE3(SO3(), Vec3(-1.15 * i, 0, 0)));
        frame->time_stamp_ = i;
        frame->SetKeyFrame();
        map->InsertKeyFrame(frame);
        frames.push_back(frame);
    }
    {
        Backend backend;
        backend.SetMap(map);
        // The drifted chain ends at 2.3 m; an independent loop measures 2 m.
        backend.AddLoopConstraint(frames.front(), frames.back(),
            SE3(SO3(), Vec3(-2, 0, 0)), 40, {});
        backend.Stop();
    }
    EXPECT_LT(frames.front()->Pose().log().norm(), 1e-10);
    EXPECT_LT(frames.back()->Pose().inverse().translation().x(), 2.3);
    std::ifstream summary(std::string(directory) + "/optimization.csv");
    std::string header, row;
    ASSERT_TRUE(static_cast<bool>(std::getline(summary, header)));
    ASSERT_TRUE(static_cast<bool>(std::getline(summary, row)));
    auto split = [](const std::string& value) {
        std::vector<std::string> result;
        std::istringstream stream(value);
        std::string field;
        while (std::getline(stream, field, ',')) result.push_back(field);
        return result;
    };
    const auto names = split(header), values = split(row);
    ASSERT_EQ(names.size(), values.size());
    std::map<std::string, std::string> metrics;
    for (size_t i = 0; i < names.size(); ++i) metrics[names[i]] = values[i];
    EXPECT_EQ(metrics.at("ba"), "disabled");
    EXPECT_LT(std::stod(metrics.at("cost_after")), std::stod(metrics.at("cost_before")));
    EXPECT_LT(std::stod(metrics.at("loop_translation_graph_m")),
              std::stod(metrics.at("loop_translation_before_m")));
    EXPECT_GT(std::stod(metrics.at("final_max_translation_m")), .01);
    std::ifstream poses(std::string(directory) + "/optimization_poses.csv");
    size_t lines = 0;
    while (std::getline(poses, row)) ++lines;
    EXPECT_EQ(lines, 10u);  // Header + three stages for each of three poses.
    summary.close();
    poses.close();
    std::remove((std::string(directory) + "/optimization.csv").c_str());
    std::remove((std::string(directory) + "/optimization_poses.csv").c_str());
    rmdir(directory);
    Config::ClearOverrides();
}

TEST(Backend, RelativePoseEdgeUsesCameraToWorldMeasurementWithTcwVertices) {
    using namespace myslam;
    VertexPose from, to;
    from.setEstimate(SE3(SO3::exp(Vec3(.1, -.2, .3)), Vec3(.2, .4, -.1)));
    to.setEstimate(SE3(SO3::exp(Vec3(-.2, .1, .4)), Vec3(-2, .3, .1)));
    EdgeRelativePose edge;
    edge.setVertex(0, &from);
    edge.setVertex(1, &to);
    edge.setMeasurement(from.estimate() * to.estimate().inverse());
    edge.computeError();
    EXPECT_LT(edge.error().norm(), 1e-10);
    edge.setMeasurement(to.estimate() * from.estimate().inverse());
    edge.computeError();
    EXPECT_GT(edge.error().norm(), 1.0);
}

TEST(Backend, GlobalBaPreservesLoopCorrectionWhenPixelsPreferDriftedChain) {
    using namespace myslam;
    // Independent stereo observations prefer the drifted endpoint at 2.3 m.
    // The verified loop says 2 m. BA must not silently undo that correction.
    for (double spacing : {1.0, 1.15}) {
        Config::ClearOverrides();
        Config::SetOverride("backend.run_global_ba", "1");
        Config::SetOverride("backend.global_ba_max_keyframes", "400");
        Config::SetOverride("backend.pose_graph_huber_delta", "3.0");
        Config::SetOverride("map.landmark_culling_age", "6");
        char directory[] = "/tmp/myslam-backend-loop-ba-XXXXXX";
        ASSERT_NE(mkdtemp(directory), nullptr);
        Config::SetOverride("output_dir", directory);
        auto map = std::make_shared<Map>();
        auto left = std::make_shared<Camera>(277.128, 277.128, 160, 120, .1, SE3());
        auto right = std::make_shared<Camera>(277.128, 277.128, 160, 120,
            .1, SE3(SO3(), Vec3(-.1, 0, 0)));
        std::vector<Frame::Ptr> frames;
        for (int i = 0; i < 3; ++i) {
            auto frame = Frame::CreateFrame();
            frame->SetPose(SE3(SO3(), Vec3(-spacing * i, 0, 0)));
            frame->time_stamp_ = i;
            frame->SetKeyFrame();
            map->InsertKeyFrame(frame);
            frames.push_back(frame);
        }
        std::vector<MapPoint::Ptr> points;
        for (int y = -3; y <= 3; ++y) {
            for (int x = -4; x <= 4; ++x) {
                auto point = MapPoint::CreateNewMappoint();
                point->SetPos(Vec3(1 + .12 * x, .1 * y, 3 + .1 * (x + 4)));
                for (const auto& frame : frames) {
                    for (bool is_left : {true, false}) {
                        const Vec2 pixel = (is_left ? left : right)->world2pixel(
                            point->Pos(), frame->Pose());
                        auto feature = std::make_shared<Feature>(frame,
                            cv::KeyPoint(pixel.x(), pixel.y(), 7));
                        feature->is_on_left_image_ = is_left;
                        feature->map_point_ = point;
                        point->AddObservation(feature);
                        (is_left ? frame->features_left_ : frame->features_right_)
                            .push_back(feature);
                    }
                }
                map->InsertMapPoint(point);
                points.push_back(point);
            }
        }
        {
            Backend backend;
            backend.SetMap(map);
            backend.SetCameras(left, right);
            backend.AddLoopConstraint(frames.front(), frames.back(),
                SE3(SO3(), Vec3(-2, 0, 0)), 40, {});
            backend.Stop();
        }
        std::ifstream summary(std::string(directory) + "/optimization.csv");
        std::string header, row, name, value;
        ASSERT_TRUE(static_cast<bool>(std::getline(summary, header)));
        ASSERT_TRUE(static_cast<bool>(std::getline(summary, row)));
        std::istringstream names(header), values(row);
        std::map<std::string, std::string> metrics;
        while (std::getline(names, name, ',') && std::getline(values, value, ',')) {
            metrics[name] = value;
        }
        EXPECT_LE(std::stod(metrics.at("loop_translation_final_m")),
                  std::stod(metrics.at("loop_translation_graph_m")) + .020001);
        EXPECT_LE(std::stod(metrics.at("loop_rotation_final_rad")),
                  std::stod(metrics.at("loop_rotation_graph_rad")) + .008727);
        EXPECT_LT(frames.front()->Pose().log().norm(), 1e-10);
        if (spacing == 1.0) {
            EXPECT_EQ(metrics.at("ba"), "ran");
        } else {
            EXPECT_EQ(metrics.at("ba"), "rejected_loop_regression");
            // A rejected candidate must not prune observations as a side effect.
            for (const auto& point : points) EXPECT_EQ(point->ObservedTimes(), 6);
            for (const auto& frame : frames) {
                for (const auto& feature : frame->features_left_) EXPECT_FALSE(feature->is_outlier_);
                for (const auto& feature : frame->features_right_) EXPECT_FALSE(feature->is_outlier_);
            }
        }
        summary.close();
        std::remove((std::string(directory) + "/optimization.csv").c_str());
        std::remove((std::string(directory) + "/optimization_poses.csv").c_str());
        rmdir(directory);
    }
    Config::ClearOverrides();
}
