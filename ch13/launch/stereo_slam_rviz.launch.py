from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("myslam")
    forwarded_defaults = {
        "left_image_topic": "/stereo/left/image_rect",
        "right_image_topic": "/stereo/right/image_rect",
        "left_camera_info_topic": "/stereo/left/camera_info",
        "right_camera_info_topic": "/stereo/right/camera_info",
        "camera_frame": "stereo_left_optical_frame",
        "map_frame": "map",
        "odom_frame": "odom",
        "output_dir": "ros2_output",
        "image_scale": "1.0",
        "fx": "0.0",
        "fy": "0.0",
        "cx": "0.0",
        "cy": "0.0",
        "baseline": "0.0",
        "align_to_odom": "true",
        "use_sim_time": "true",
    }
    arguments = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in forwarded_defaults.items()
    ]
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [package_share, "launch", "stereo_slam.launch.py"])),
        launch_arguments={
            name: LaunchConfiguration(name) for name in forwarded_defaults
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution(
            [package_share, "rviz", "stereo_slam.rviz"])],
        parameters=[{"use_sim_time": True}],
    )
    return LaunchDescription(arguments + [slam_launch, rviz])
