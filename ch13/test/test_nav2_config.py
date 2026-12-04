"""Resolve the real Nav2 defaults and verify the project's merged parameters."""
import ast
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "gazebo_nav2", ROOT / "launch/gazebo_nav2.launch.py")
launch_file = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_file)
try:
    NAV2_SHARE = get_package_share_directory("nav2_bringup")
except PackageNotFoundError:
    NAV2_SHARE = None


class NavigationConfig(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.logdir = tempfile.TemporaryDirectory(prefix="myslam-launch-test-")
        cls.environment = patch.dict(os.environ, ROS_LOG_DIR=cls.logdir.name)
        cls.environment.start()

    @classmethod
    def tearDownClass(cls):
        cls.environment.stop()
        cls.logdir.cleanup()

    def test_mapping_does_not_resolve_nav2(self):
        original = launch_file.FindPackageShare

        def find(name):
            self.assertNotEqual(name, "nav2_bringup")
            return original(name)

        with patch.object(launch_file, "FindPackageShare", side_effect=find):
            description = launch_file.generate_launch_description()
        action = next(a for a in description.entities
                      if isinstance(a, OpaqueFunction) and a.condition is not None)
        context = LaunchContext()
        context.launch_configurations["use_nav2"] = "false"
        self.assertFalse(action.condition.evaluate(context))

    def test_wheel_joint_states_are_bridged_from_gazebo(self):
        description = launch_file.generate_launch_description()
        arguments = [part.text for action in description.entities
                     if isinstance(action, Node) for argument in action.cmd for part in argument
                     if isinstance(part, TextSubstitution)]
        self.assertIn("/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model", arguments)
        self.assertIn("/imu@sensor_msgs/msg/Imu[gz.msgs.IMU", arguments)

    def test_only_selected_slam_backend_runs(self):
        description = launch_file.generate_launch_description()
        includes = [a for a in description.entities if isinstance(a, IncludeLaunchDescription)]
        legacy = next(a for a in includes if "use_wheel_odometry" in dict(a.launch_arguments))
        vins = next(a for a in includes if "initial_map_yaw" in dict(a.launch_arguments)
                    and "use_wheel_odometry" not in dict(a.launch_arguments))
        for backend in ("myslam", "vins_fusion"):
            context = LaunchContext()
            context.launch_configurations["slam_backend"] = backend
            context.launch_configurations["map_yaml"] = ""
            self.assertEqual(legacy.condition.evaluate(context), backend == "myslam")
            self.assertEqual(vins.condition.evaluate(context), backend == "vins_fusion")
            context.launch_configurations["map_yaml"] = "/tmp/saved_map.yaml"
            self.assertFalse(legacy.condition.evaluate(context))
            self.assertFalse(vins.condition.evaluate(context))

    def test_gazebo_enables_wheel_fusion(self):
        description = launch_file.generate_launch_description()
        slam_arguments = next(dict(action.launch_arguments) for action in description.entities
                              if isinstance(action, IncludeLaunchDescription) and
                              "use_wheel_odometry" in dict(action.launch_arguments))
        self.assertEqual(slam_arguments["use_wheel_odometry"], "true")
        self.assertEqual(slam_arguments["wheel_planar_motion"], "true")
        for yaw in ("0.0", "0.5", "-0.7"):
            context = LaunchContext()
            context.launch_configurations["spawn_yaw"] = yaw
            self.assertEqual(slam_arguments["initial_map_yaw"].perform(context), yaw)

    def resolve_navigation(self, saved_map=""):
        shares = {"myslam": str(ROOT),
                  "nav2_bringup": NAV2_SHARE}
        with patch.object(launch_file, "FindPackageShare") as find:
            find.side_effect = lambda name: type(
                "Share", (), {"perform": lambda self, context: shares[name]})()
            context = LaunchContext()
            context.launch_configurations.update(map_yaml=saved_map, spawn_yaw="0.5")
            actions = launch_file._navigation_actions(context)
        arguments = dict(actions[-1].launch_arguments)
        filename = arguments["params_file"]
        try:
            with open(filename) as stream:
                params = yaml.safe_load(stream)
        finally:
            os.unlink(filename)
        return actions, params

    @unittest.skipUnless(NAV2_SHARE, "Nav2 is optional in mapping mode")
    def test_resolved_stereo_navigation_parameters(self):
        _, params = self.resolve_navigation()
        local = params["local_costmap"]["local_costmap"]["ros__parameters"]
        glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
        voxel = local["voxel_layer"]
        self.assertGreater(voxel["z_resolution"] * voxel["z_voxels"],
                           voxel["max_obstacle_height"])
        self.assertEqual(voxel["scan"]["data_type"], "PointCloud2")
        self.assertTrue(voxel["scan"]["marking"])
        self.assertFalse(voxel["scan"]["clearing"])
        self.assertEqual(set(voxel["observation_sources"].split()), {"scan", "clearing"})
        self.assertEqual(voxel["clearing"]["topic"], "/stereo/depth/filtered_points")
        self.assertTrue(voxel["clearing"]["clearing"])
        self.assertFalse(voxel["clearing"]["marking"])
        self.assertFalse(glob["obstacle_layer"]["enabled"])
        footprint = ast.literal_eval(local["footprint"])
        self.assertEqual(local["footprint"], glob["footprint"])
        self.assertGreater(min(abs(p[0]) for p in footprint), .18)
        self.assertGreater(min(abs(p[1]) for p in footprint), .1875)
        follow = params["controller_server"]["ros__parameters"]["FollowPath"]
        self.assertIn("ObstacleFootprint", follow["critics"])
        # Upstream configuration must survive the merge.
        self.assertEqual(follow["plugin"], "dwb_core::DWBLocalPlanner")
        self.assertIn("planner_server", params)


    @unittest.skipUnless(NAV2_SHARE, "Nav2 is optional in mapping mode")
    def test_saved_map_localizes_and_avoids_with_stereo(self):
        saved_map = "/tmp/saved_map.yaml"
        actions, params = self.resolve_navigation(saved_map)
        self.assertEqual(dict(actions[-2].launch_arguments)["map"], saved_map)
        amcl = params["amcl"]["ros__parameters"]
        self.assertEqual(amcl["scan_topic"], "/stereo/depth/localization_scan")
        local = params["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertIn("voxel_layer", local["plugins"])
        voxel = local["voxel_layer"]
        self.assertEqual(voxel["scan"]["topic"], "/stereo/depth/points")
        self.assertEqual(voxel["clearing"]["topic"], "/stereo/depth/filtered_points")
        self.assertGreater(voxel["scan"]["expected_update_rate"], 0.0)


if __name__ == "__main__":
    unittest.main()
