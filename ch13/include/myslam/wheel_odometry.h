#pragma once

#include <cmath>
#include <algorithm>
#include "myslam/config.h"

namespace myslam {

// Nominal fusion weights, not a claim that wheel odometry has calibrated noise.
// The stronger height/tilt terms are only enabled for the flat Gazebo robot.
struct WheelOdometryOptions {
    bool enabled = false;
    bool planar = false;
    double translation_sigma = .05;
    double rotation_sigma = .05;
    double height_sigma = .01;
    double tilt_sigma = .01;

    static WheelOdometryOptions FromConfig() {
        WheelOdometryOptions options;
        options.enabled = Config::GetOr<int>("odometry.enabled", 0) != 0;
        options.planar = Config::GetOr<int>("odometry.planar", 0) != 0;
        const auto positive = [](const char* key, double fallback) {
            const double value = Config::GetOr<double>(key, fallback);
            return std::isfinite(value) && value > 0 ? value : fallback;
        };
        options.translation_sigma = positive("odometry.translation_sigma", .05);
        options.rotation_sigma = positive("odometry.rotation_sigma", .05);
        options.height_sigma = positive("odometry.height_sigma", .01);
        options.tilt_sigma = positive("odometry.tilt_sigma", .01);
        return options;
    }

    Mat66 Information(const SE3& T_odom_camera) const {
        Mat66 information = Mat66::Zero();
        const double translation_weight = 1. / (translation_sigma * translation_sigma);
        const double rotation_weight = 1. / (rotation_sigma * rotation_sigma);
        information.topLeftCorner<3, 3>() = Mat33::Identity() * translation_weight;
        information.bottomRightCorner<3, 3>() = Mat33::Identity() * rotation_weight;
        if (planar) {
            const Vec3 up = T_odom_camera.rotationMatrix().transpose() * Vec3::UnitZ();
            const Mat33 vertical = up * up.transpose();
            information.topLeftCorner<3, 3>() += vertical *
                (1. / (height_sigma * height_sigma) - translation_weight);
            information.bottomRightCorner<3, 3>() += (Mat33::Identity() - vertical) *
                (1. / (tilt_sigma * tilt_sigma) - rotation_weight);
        }
        return information;
    }

    bool ConsistentPlanarLoop(const SE3& relative, const SE3& odom_current,
                              const SE3& odom_candidate) const {
        if (!enabled || !planar) return true;
        const Vec3 up_current = odom_current.rotationMatrix().transpose() * Vec3::UnitZ();
        const Vec3 up_candidate = odom_candidate.rotationMatrix().transpose() * Vec3::UnitZ();
        const SE3 expected = odom_current.inverse() * odom_candidate;
        const double height_error = std::abs(up_current.dot(
            relative.translation() - expected.translation()));
        const double cosine = up_current.dot(relative.rotationMatrix() * up_candidate);
        const double tilt_error = std::acos(std::max(-1., std::min(1., cosine)));
        return height_error <= .10 && tilt_error <= .10;
    }

    Mat66 PlanarInformation(const SE3& T_odom_camera) const {
        const Vec3 up = T_odom_camera.rotationMatrix().transpose() * Vec3::UnitZ();
        const Mat33 vertical = up * up.transpose();
        Mat66 information = Mat66::Zero();
        information.topLeftCorner<3, 3>() = vertical / (height_sigma * height_sigma);
        information.bottomRightCorner<3, 3>() =
            (Mat33::Identity() - vertical) / (tilt_sigma * tilt_sigma);
        return information;
    }
};

}  // namespace myslam
