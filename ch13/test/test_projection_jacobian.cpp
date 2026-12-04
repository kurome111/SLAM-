#include <gtest/gtest.h>
#include "myslam/g2o_types.h"
#include <g2o/core/jacobian_workspace.h>

class InspectProjection : public myslam::EdgeProjection {
 public:
    using EdgeProjection::EdgeProjection;
    Eigen::Matrix<double, 2, 6> PoseJacobian() {
        linearizeOplus();
        return _jacobianOplusXi;
    }
    Eigen::Matrix<double, 2, 3> PointJacobian() {
        linearizeOplus();
        return _jacobianOplusXj;
    }
};

TEST(ProjectionJacobian, MatchesFiniteDifferencesWithStereoExtrinsics) {
    const Mat33 K = (Mat33() << 277.128, 0, 160, 0, 277.128, 120, 0, 0, 1).finished();
    const SE3 Tcw(SO3::exp(Vec3(.1, -.2, .05)), Vec3(.2, -.1, .3));
    const Vec3 position(.3, -.2, 3.);
    for (const auto& extrinsic : {SE3(),
            SE3(SO3(), Vec3(-.1, 0, 0)),
            SE3(SO3::exp(Vec3(.04, -.02, .03)), Vec3(-.1, .01, .02))}) {
        myslam::VertexPose pose;
        myslam::VertexXYZ point;
        pose.setEstimate(Tcw);
        point.setEstimate(position);
        InspectProjection edge(K, extrinsic);
        edge.setVertex(0, &pose);
        edge.setVertex(1, &point);
        edge.setMeasurement(Vec2(180, 130));
        g2o::JacobianWorkspace workspace;
        workspace.updateSize(&edge);
        ASSERT_TRUE(workspace.allocate());
        static_cast<g2o::OptimizableGraph::Edge*>(&edge)->linearizeOplus(workspace);
        const auto analytic_pose = edge.PoseJacobian();
        const auto analytic_point = edge.PointJacobian();
        constexpr double epsilon = 1e-7;
        Eigen::Matrix<double, 2, 6> numeric_pose;
        Eigen::Matrix<double, 2, 3> numeric_point;
        for (int j = 0; j < 6; ++j) {
            Vec6 delta = Vec6::Zero(); delta[j] = epsilon;
            pose.setEstimate(SE3::exp(delta) * Tcw);
            edge.computeError(); const Vec2 plus = edge.error();
            pose.setEstimate(SE3::exp(-delta) * Tcw);
            edge.computeError(); const Vec2 minus = edge.error();
            numeric_pose.col(j) = (plus - minus) / (2 * epsilon);
        }
        pose.setEstimate(Tcw);
        for (int j = 0; j < 3; ++j) {
            Vec3 delta = Vec3::Zero(); delta[j] = epsilon;
            point.setEstimate(position + delta);
            edge.computeError(); const Vec2 plus = edge.error();
            point.setEstimate(position - delta);
            edge.computeError(); const Vec2 minus = edge.error();
            numeric_point.col(j) = (plus - minus) / (2 * epsilon);
        }
        EXPECT_LT((analytic_pose - numeric_pose).cwiseAbs().maxCoeff(), 1e-5);
        EXPECT_LT((analytic_point - numeric_point).cwiseAbs().maxCoeff(), 1e-5);
    }
}
