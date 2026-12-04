#include <gtest/gtest.h>
#include "myslam/g2o_types.h"
#include "myslam/wheel_odometry.h"

TEST(WheelOdometry, PlanarPriorAllowsHorizontalMotionAndYaw) {
    myslam::WheelOdometryOptions options;
    options.enabled = options.planar = true;
    const SE3 camera(SO3::exp(Vec3(.2, -.4, .1)), Vec3(.2, .05, .21));
    const Vec3 up = camera.rotationMatrix().transpose() * Vec3::UnitZ();
    const Vec3 horizontal = up.unitOrthogonal();
    myslam::VertexPose pose;
    myslam::EdgePosePrior edge;
    edge.setVertex(0, &pose);
    edge.setMeasurement(SE3());
    edge.setInformation(options.PlanarInformation(camera));
    pose.setEstimate(SE3(SO3::exp(up * 1.4), horizontal * 4.));
    edge.computeError();
    EXPECT_NEAR(edge.chi2(), 0., 1e-8);
    pose.setEstimate(SE3(SO3(), up * .2));
    edge.computeError();
    EXPECT_GT(edge.chi2(), 300.);
    pose.setEstimate(SE3(SO3::exp(horizontal * .2), Vec3::Zero()));
    edge.computeError();
    EXPECT_GT(edge.chi2(), 300.);
}

TEST(WheelOdometry, RejectsImpossiblePlanarLoopHeightAndTilt) {
    myslam::WheelOdometryOptions options;
    options.enabled = options.planar = true;
    const SE3 candidate(SO3(), Vec3(1, 2, .21));
    const SE3 current(SO3::exp(Vec3(0, 0, .8)), Vec3(2, 1, .21));
    const SE3 relative = current.inverse() * candidate;
    EXPECT_TRUE(options.ConsistentPlanarLoop(relative, current, candidate));
    EXPECT_FALSE(options.ConsistentPlanarLoop(
        SE3(SO3(), Vec3(0, 0, .3)) * relative, current, candidate));
    EXPECT_FALSE(options.ConsistentPlanarLoop(
        SE3(SO3::exp(Vec3(.2, 0, 0)), Vec3::Zero()) * relative, current, candidate));
    options.planar = false;
    EXPECT_TRUE(options.ConsistentPlanarLoop(
        SE3(SO3(), Vec3(0, 0, .3)) * relative, current, candidate));
}
