"""Official stereo-IMU VINS and loop fusion, adapted to native ROS 2."""
import json
import os
from pathlib import Path
import re
import shutil

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = Path(get_package_share_directory("myslam"))
    prefix = Path(get_package_prefix("myslam"))
    for executable in ("vins_fusion_node", "vins_loop_fusion_node", "vins_mapping_bridge"):
        if not (prefix / "lib/myslam" / executable).is_file():
            raise RuntimeError(f"Missing {executable}; build myslam with BUILD_VINS_FUSION=ON")
    output = Path(LaunchConfiguration("output_dir").perform(context)).expanduser().resolve()
    config_dir = output / "vins_config"
    graph_dir = output / "pose_graph"
    config_dir.mkdir(parents=True, exist_ok=True)
    graph_dir.mkdir(parents=True, exist_ok=True)
    template = share / "config/vins_fusion"
    config = (template / "stereo_imu.yaml").read_text()
    for name, path in (("output_path", str(output)), ("pose_graph_save_path", str(graph_dir) + "/")):
        config = re.sub(rf"(?m)^{name}:.*$", lambda _: f"{name}: {json.dumps(path)}", config)
    for camera in ("left.yaml", "right.yaml"):
        shutil.copyfile(template / camera, config_dir / camera)
    config_path = config_dir / "stereo_imu.yaml"
    config_path.write_text(config)
    sim_time = LaunchConfiguration("use_sim_time")
    return [
        Node(package="myslam", executable="vins_fusion_node", name="vins_estimator",
             output="both", arguments=[str(config_path)], parameters=[{"use_sim_time": sim_time}]),
        Node(package="myslam", executable="vins_loop_fusion_node", name="loop_fusion",
             output="both", arguments=[str(config_path)], parameters=[{"use_sim_time": sim_time}],
             condition=IfCondition(LaunchConfiguration("use_loop_closure"))),
        Node(package="myslam", executable="vins_mapping_bridge", name="vins_mapping_bridge",
             output="both", parameters=[{"use_sim_time": sim_time, "output_dir": str(output),
                 "initial_map_yaw": LaunchConfiguration("initial_map_yaw")}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("initial_map_yaw", default_value="0.0"),
        DeclareLaunchArgument("output_dir", default_value=os.path.abspath("vins_output")),
        DeclareLaunchArgument("use_loop_closure", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
