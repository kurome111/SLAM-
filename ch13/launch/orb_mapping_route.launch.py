"""Reuse stereo_lab's simulator, sensors, depth mapper and RViz with ORB-SLAM3."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    shared_path = Path(get_package_share_directory("myslam")) / "launch/gazebo_nav2.launch.py"
    shared = PythonLaunchDescriptionSource(str(shared_path)).get_launch_description(LaunchContext())
    estimators = ("stereo_slam.launch.py", "vins_fusion.launch.py")
    common = [
        action for action in shared.entities
        if not (isinstance(action, IncludeLaunchDescription)
                and any(f"'{name}'" in action.launch_description_source.location
                        for name in estimators))
    ]
    if len(shared.entities) - len(common) != len(estimators):
        raise RuntimeError("Could not isolate the two estimators in gazebo_nav2.launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("orb_executable"),
        DeclareLaunchArgument("orb_vocabulary"),
        DeclareLaunchArgument("orb_settings"),
        *common,
        Node(
            executable=LaunchConfiguration("orb_executable"),
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "output_dir": LaunchConfiguration("output_dir"),
                "initial_map_yaw": ParameterValue(LaunchConfiguration("spawn_yaw"), value_type=float),
                "settings": ParameterValue(LaunchConfiguration("orb_settings"), value_type=str),
                "vocabulary": ParameterValue(LaunchConfiguration("orb_vocabulary"), value_type=str),
            }],
        ),
    ])
