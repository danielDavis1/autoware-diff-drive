from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def _load_calibration(context):
    calibration_path = Path(LaunchConfiguration("calibration_file").perform(context))
    data = yaml.safe_load(calibration_path.read_text())

    frames = data["frames"]
    transforms = data["transforms"]

    base_frame = LaunchConfiguration("base_frame").perform(context) or frames["base_frame"]
    gps_frame = LaunchConfiguration("gps_frame").perform(context) or frames["gps_frame"]
    livox_frame = LaunchConfiguration("livox_frame").perform(context) or frames["livox_frame"]
    camera_frame = LaunchConfiguration("camera_frame").perform(context) or frames["camera_frame"]

    actions = []
    if LaunchConfiguration("use_static_tf").perform(context).lower() == "true":
        for name, child_frame in (
            ("gps", gps_frame),
            ("livox", livox_frame),
            ("camera", camera_frame),
        ):
            xyz = transforms[name]["xyz"]
            rpy = transforms[name]["rpy"]
            actions.append(
                Node(
                    package="tf2_ros",
                    executable="static_transform_publisher",
                    name=f"{name}_static_tf",
                    arguments=[
                        str(xyz[0]),
                        str(xyz[1]),
                        str(xyz[2]),
                        str(rpy[0]),
                        str(rpy[1]),
                        str(rpy[2]),
                        base_frame,
                        child_frame,
                    ],
                )
            )
    return actions


def generate_launch_description():
    use_namespace = LaunchConfiguration("use_namespace")
    namespace = LaunchConfiguration("namespace")
    use_realsense = LaunchConfiguration("use_realsense")
    use_mid360 = LaunchConfiguration("use_mid360")
    use_gps = LaunchConfiguration("use_gps")
    calibration_file = LaunchConfiguration("calibration_file")
    mid360_param_file = LaunchConfiguration("mid360_param_file")

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"])),
        condition=IfCondition(use_realsense),
        launch_arguments={
            "camera_name": "camera",
            "camera_namespace": "",
            "pointcloud.enable": "true",
            "align_depth.enable": "true",
            "enable_color": "true",
            "enable_depth": "true",
            "enable_infra1": "false",
            "enable_infra2": "false",
            "enable_gyro": "true",
            "enable_accel": "true",
            "unite_imu_method": "2",
        }.items(),
    )

    mid360_driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        condition=IfCondition(use_mid360),
        output="screen",
        parameters=[mid360_param_file],
    )

    gps_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("um982_nmea_driver"), "launch", "um982_nav_launch.py"])
        ),
        condition=IfCondition(use_gps),
        launch_arguments={
            "port": LaunchConfiguration("gps_port"),
            "baud": LaunchConfiguration("gps_baud"),
            "frame_id": LaunchConfiguration("gps_frame"),
            "base_frame_id": LaunchConfiguration("base_frame"),
        }.items(),
    )

    namespaced_group = GroupAction(
        actions=[
            PushRosNamespace(namespace),
            realsense_launch,
            mid360_driver,
            gps_launch,
            OpaqueFunction(function=_load_calibration),
        ],
        condition=IfCondition(use_namespace),
    )

    default_group = GroupAction(
        actions=[
            realsense_launch,
            mid360_driver,
            gps_launch,
            OpaqueFunction(function=_load_calibration),
        ],
        condition=UnlessCondition(use_namespace),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_namespace", default_value="false"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("use_realsense", default_value="false"),
            DeclareLaunchArgument("use_mid360", default_value="true"),
            DeclareLaunchArgument("use_gps", default_value="true"),
            DeclareLaunchArgument("use_static_tf", default_value="true"),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=str(
                    Path(__file__).resolve().parents[1] / "config" / "sensor_kit_calibration.yaml"
                ),
            ),
            DeclareLaunchArgument(
                "mid360_param_file",
                default_value=str(
                    Path(__file__).resolve().parents[1] / "config" / "mid360_driver.param.yaml"
                ),
            ),
            DeclareLaunchArgument("gps_port", default_value="/dev/ttyUSB1"),
            DeclareLaunchArgument("gps_baud", default_value="115200"),
            DeclareLaunchArgument("base_frame", default_value=""),
            DeclareLaunchArgument("gps_frame", default_value=""),
            DeclareLaunchArgument("livox_frame", default_value=""),
            DeclareLaunchArgument("camera_frame", default_value=""),
            namespaced_group,
            default_group,
        ]
    )
