from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
import os
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("myslam")
    dataset_dir = LaunchConfiguration("dataset_dir")
    playback_rate = LaunchConfiguration("playback_rate")
    max_frames = LaunchConfiguration("max_frames")
    use_rviz = LaunchConfiguration("use_rviz")
    output_dir = LaunchConfiguration("output_dir")

    arguments = [
        DeclareLaunchArgument(
            "dataset_dir", default_value="V1_01_easy/mav0",
            description="Path to the EuRoC mav0 directory"),
        DeclareLaunchArgument(
            "playback_rate", default_value="1.0",
            description="EuRoC playback speed multiplier"),
        DeclareLaunchArgument(
            "max_frames", default_value="-1",
            description="Maximum frames to publish; -1 means all"),
        DeclareLaunchArgument(
            "use_rviz", default_value="true",
            description="Start RViz2 with the supplied SLAM layout"),
        DeclareLaunchArgument(
            "output_dir", default_value=os.path.abspath("ros2_output"),
            description="Absolute directory for trajectory and map output"),
    ]

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [package_share, "launch", "stereo_slam.launch.py"])),
        launch_arguments={
            "align_to_odom": "false",
            "use_sim_time": "true",
            "output_dir": output_dir,
        }.items(),
    )
    publisher = Node(
        package="myslam",
        executable="euroc_stereo_publisher",
        name="euroc_stereo_publisher",
        output="screen",
        parameters=[{
            "dataset_dir": dataset_dir,
            "playback_rate": playback_rate,
            "max_frames": max_frames,
        }],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", PathJoinSubstitution(
            [package_share, "rviz", "stereo_slam.rviz"])],
        parameters=[{"use_sim_time": True}],
    )
    return LaunchDescription(arguments + [slam, publisher, rviz])
