import os

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    Command,
    EqualsSubstitution,
    IfElseSubstitution,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _merge_parameters(defaults, overrides):
    """Merge nested parameter maps, including new observation sources."""
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(defaults.get(key), dict):
            _merge_parameters(defaults[key], value)
        else:
            defaults[key] = value
    return defaults


def _prepare_output_directory(context):
    map_yaml = LaunchConfiguration("map_yaml").perform(context)
    if map_yaml:
        if LaunchConfiguration("dense_map_path").perform(context):
            raise ValueError("dense_map_path requires online mapping")
        if not os.path.isfile(map_yaml):
            raise ValueError(f"Saved map YAML not found: {map_yaml}")
        if not IfCondition(LaunchConfiguration("use_nav2")).evaluate(context):
            raise ValueError("Saved-map mode requires use_nav2:=true")
    os.makedirs(LaunchConfiguration("output_dir").perform(context), exist_ok=True)
    return []


def _navigation_actions(context):
    # Resolve Nav2 only when enabled, so mapping does not require Nav2 packages.
    import tempfile
    import yaml

    nav2_share = FindPackageShare("nav2_bringup").perform(context)
    package_share = FindPackageShare("myslam").perform(context)
    with open(os.path.join(nav2_share, "params", "nav2_params.yaml")) as stream:
        params = yaml.safe_load(stream)
    with open(os.path.join(package_share, "config", "nav2_stereo.yaml")) as stream:
        _merge_parameters(params, yaml.safe_load(stream))
    map_yaml = LaunchConfiguration("map_yaml").perform(context)
    if map_yaml:
        amcl = params["amcl"]["ros__parameters"]
        amcl.update({
            "scan_topic": "/stereo/depth/localization_scan",
            "set_initial_pose": True,
            # Prior from the known spawn used by this simulation launch.
            "initial_pose": {
                "x": 0.0, "y": 0.0, "z": 0.0,
                "yaw": float(LaunchConfiguration("spawn_yaw").perform(context)),
            },
            "update_min_d": 0.10,
            "update_min_a": 0.12,
        })
        local = params["local_costmap"]["local_costmap"]["ros__parameters"]
        voxel = local["voxel_layer"]
        # Stop the controller if fresh obstacle observations are unavailable.
        voxel["scan"]["expected_update_rate"] = 0.8
        voxel["clearing"]["expected_update_rate"] = 0.8

    # Humble's RewrittenYaml only replaces existing leaves; it cannot add the
    # clearing source or a footprint to the upstream example parameters.
    with tempfile.NamedTemporaryFile(mode="w", prefix="myslam-nav2-",
                                     suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(params, stream)
        params_file = stream.name

    def cleanup(_context):
        if os.path.exists(params_file):
            os.unlink(params_file)
        return []

    actions = [RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=cleanup)]))]
    if map_yaml:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                nav2_share, "launch", "localization_launch.py")),
            launch_arguments={"use_sim_time": "true", "autostart": "true",
                              "map": os.path.abspath(map_yaml),
                              "params_file": params_file}.items(),
        ))
    actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                nav2_share, "launch", "navigation_launch.py")),
            launch_arguments={"use_sim_time": "true", "autostart": "true",
                              "params_file": params_file}.items()))
    return actions


def generate_launch_description():
    package_share = FindPackageShare("myslam")
    ros_gz_sim_share = FindPackageShare("ros_gz_sim")

    world = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("use_rviz")
    use_nav2 = LaunchConfiguration("use_nav2")
    output_dir = LaunchConfiguration("output_dir")
    mapping = EqualsSubstitution(LaunchConfiguration("map_yaml"), "")
    robot_description = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([package_share, "urdf", "stereo_robot.urdf.xacro"]),
    ])

    arguments = [
        DeclareLaunchArgument(
            "world",
            default_value=PathJoinSubstitution(
                [package_share, "worlds", "stereo_lab.world"])),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("use_nav2", default_value="true"),
        DeclareLaunchArgument("map_yaml", default_value="",
                              description="Saved occupancy map YAML for AMCL navigation"),
        DeclareLaunchArgument("mapping_depth_mode", default_value="legacy",
                              choices=["legacy", "edge_consistency"],
                              description="Depth policy for global mapping and PLY export"),
        DeclareLaunchArgument("dense_map_path", default_value="",
                              description="Optional global 3D PLY output on shutdown"),
        DeclareLaunchArgument("gazebo_gui", default_value="true",
                              description="Open the Gazebo graphical client"),
        DeclareLaunchArgument(
            "max_mapping_scans", default_value="2000",
            description="Resident raw-depth scan budget; older scans are archived, not discarded"),
        DeclareLaunchArgument("slam_backend", default_value="vins_fusion",
                              choices=["vins_fusion", "myslam"]),
        DeclareLaunchArgument(
            "spawn_yaw", default_value="0.5",
            description="Initial heading in radians; face a nearby textured block"),
        DeclareLaunchArgument(
            "output_dir", default_value=os.path.abspath("gazebo_output")),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [ros_gz_sim_share, "launch", "gz_sim.launch.py"])),
        launch_arguments={
            "gz_args": [
                IfElseSubstitution(LaunchConfiguration("gazebo_gui"),
                                   if_value="-r -v 3 ", else_value="-s -r -v 3 "),
                world,
            ],
            "gz_version": "8",
            "on_exit_shutdown": "true",
        }.items(),
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": True,
                     "robot_description": robot_description}],
    )
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description", "-name", "stereo_robot",
            "-x", "0.0", "-y", "0.0", "-z", "0.08",
            "-Y", LaunchConfiguration("spawn_yaw"),
        ],
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/stereo/left/image_rect@sensor_msgs/msg/Image[gz.msgs.Image",
            "/stereo/right/image_rect@sensor_msgs/msg/Image[gz.msgs.Image",
            "/stereo/left/camera_info@sensor_msgs/msg/CameraInfo"
            "[gz.msgs.CameraInfo",
            "/stereo/right/camera_info@sensor_msgs/msg/CameraInfo"
            "[gz.msgs.CameraInfo",
        ],
        parameters=[{"use_sim_time": True}],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [package_share, "launch", "stereo_slam.launch.py"])),
        condition=IfCondition(AndSubstitution(mapping, EqualsSubstitution(
            LaunchConfiguration("slam_backend"), "myslam"))),
        launch_arguments={
            "left_image_topic": "/stereo/left/image_rect",
            "right_image_topic": "/stereo/right/image_rect",
            "left_camera_info_topic": "/stereo/left/camera_info",
            "right_camera_info_topic": "/stereo/right/camera_info",
            "camera_frame": "stereo_left_optical_frame",
            "map_frame": "map",
            "odom_frame": "odom",
            "align_to_odom": "true",
            # Match map axes to Gazebo world using the known spawn heading.
            "initial_map_yaw": LaunchConfiguration("spawn_yaw"),
            "use_wheel_odometry": "true",
            "wheel_planar_motion": "true",
            "use_sim_time": "true",
            "fx": "277.128",
            "fy": "277.128",
            "cx": "159.5",
            "cy": "119.5",
            "baseline": "0.10",
            # Let the spawned robot settle before choosing the world anchor.
            "startup_warmup_seconds": "1.0",
            "output_dir": output_dir,
        }.items(),
    )
    occupancy_mapper = Node(
        package="myslam",
        executable="stereo_occupancy_mapper",
        name="stereo_occupancy_mapper",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "camera_frame": "stereo_left_optical_frame",
            "publish_map": ParameterValue(mapping, value_type=bool),
            "mapping_depth_mode": LaunchConfiguration("mapping_depth_mode"),
            "dense_map_path": ParameterValue(LaunchConfiguration("dense_map_path"), value_type=str),
            "baseline": 0.10,
            "resolution": 0.05,
            "width": 12.0,
            "height": 12.0,
            "origin_x": -6.0,
            "origin_y": -6.0,
            "min_depth": 0.3,
            "max_depth": 20.0,
            "lr_tolerance": 1.0,
            "max_depth_uncertainty": 0.20,
            "filter_ground": True,
            "min_obstacle_height": 0.08,
            "max_obstacle_height": 1.4,
            "pixel_stride": ParameterValue(
                IfElseSubstitution(mapping, if_value=IfElseSubstitution(
                    EqualsSubstitution(LaunchConfiguration("dense_map_path"), ""),
                    if_value="6", else_value="3"), else_value="4"), value_type=int),
            "frame_stride": 3,
            "max_mapping_scans": ParameterValue(
                LaunchConfiguration("max_mapping_scans"), value_type=int),
            "mapping_archive_prefix": PathJoinSubstitution([output_dir, "mapping-scans"]),
        }],
    )

    vins = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [package_share, "launch", "vins_fusion.launch.py"])),
        condition=IfCondition(AndSubstitution(mapping, EqualsSubstitution(
            LaunchConfiguration("slam_backend"), "vins_fusion"))),
        launch_arguments={"use_sim_time": "true", "output_dir": output_dir,
                          "initial_map_yaw": LaunchConfiguration("spawn_yaw")}.items(),
    )

    navigation = OpaqueFunction(
        function=_navigation_actions, condition=IfCondition(use_nav2))
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", PathJoinSubstitution(
            [package_share, "rviz", "mapping_nav2.rviz"])],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(arguments + [
        AppendEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            PathJoinSubstitution([package_share, "worlds"])),
        OpaqueFunction(function=_prepare_output_directory),
        gazebo, state_publisher, spawn_robot, bridge, slam, vins, occupancy_mapper,
        navigation, rviz,
    ])
