from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("myslam")
    default_config = PathJoinSubstitution(
        [package_share, "config", "ros2_stereo.yaml"])
    default_vocabulary = PathJoinSubstitution(
        [package_share, "vocabulary", "orbvoc.dbow3"])

    arguments = [
        DeclareLaunchArgument("config_file", default_value=default_config),
        DeclareLaunchArgument(
            "vocabulary_path", default_value=default_vocabulary),
        DeclareLaunchArgument(
            "left_image_topic", default_value="/stereo/left/image_rect"),
        DeclareLaunchArgument(
            "right_image_topic", default_value="/stereo/right/image_rect"),
        DeclareLaunchArgument(
            "left_camera_info_topic",
            default_value="/stereo/left/camera_info"),
        DeclareLaunchArgument(
            "right_camera_info_topic",
            default_value="/stereo/right/camera_info"),
        DeclareLaunchArgument("camera_frame", default_value="stereo_left_optical_frame"),
        DeclareLaunchArgument("map_frame", default_value="map"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("output_dir", default_value="ros2_output"),
        DeclareLaunchArgument("image_scale", default_value="1.0"),
        DeclareLaunchArgument("fx", default_value="0.0"),
        DeclareLaunchArgument("fy", default_value="0.0"),
        DeclareLaunchArgument("cx", default_value="0.0"),
        DeclareLaunchArgument("cy", default_value="0.0"),
        DeclareLaunchArgument("baseline", default_value="0.0"),
        DeclareLaunchArgument("startup_warmup_seconds", default_value="0.0"),
        DeclareLaunchArgument("align_to_odom", default_value="true"),
        DeclareLaunchArgument("initial_map_yaw", default_value="0.0"),
        DeclareLaunchArgument("use_wheel_odometry", default_value="false"),
        DeclareLaunchArgument("wheel_planar_motion", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
    ]

    slam_node = Node(
        package="myslam",
        executable="stereo_slam_node",
        name="stereo_slam_node",
        output="both",
        parameters=[{
            "config_file": LaunchConfiguration("config_file"),
            "vocabulary_path": LaunchConfiguration("vocabulary_path"),
            "left_image_topic": LaunchConfiguration("left_image_topic"),
            "right_image_topic": LaunchConfiguration("right_image_topic"),
            "left_camera_info_topic": LaunchConfiguration(
                "left_camera_info_topic"),
            "right_camera_info_topic": LaunchConfiguration(
                "right_camera_info_topic"),
            "camera_frame": LaunchConfiguration("camera_frame"),
            "map_frame": LaunchConfiguration("map_frame"),
            "odom_frame": LaunchConfiguration("odom_frame"),
            "output_dir": LaunchConfiguration("output_dir"),
            "image_scale": LaunchConfiguration("image_scale"),
            "fx": LaunchConfiguration("fx"),
            "fy": LaunchConfiguration("fy"),
            "cx": LaunchConfiguration("cx"),
            "cy": LaunchConfiguration("cy"),
            "baseline": LaunchConfiguration("baseline"),
            "startup_warmup_seconds": LaunchConfiguration("startup_warmup_seconds"),
            "align_to_odom": LaunchConfiguration("align_to_odom"),
            "initial_map_yaw": LaunchConfiguration("initial_map_yaw"),
            "use_wheel_odometry": LaunchConfiguration("use_wheel_odometry"),
            "wheel_planar_motion": LaunchConfiguration("wheel_planar_motion"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }],
    )
    return LaunchDescription(arguments + [slam_node])
