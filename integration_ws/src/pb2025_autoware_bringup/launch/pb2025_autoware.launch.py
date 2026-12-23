from pathlib import Path
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource


def generate_launch_description():
    pkg_share = Path(get_package_share_directory("pb2025_autoware_bringup"))
    autoware_launch_share = get_package_share_directory("autoware_launch")

    point_lio_param = str(pkg_share / "config" / "point_lio_mid360.param.yaml")
    pointcloud_map_param = (
        str(Path(get_package_share_directory("autoware_map_loader")) / "config/pointcloud_map_loader.param.yaml")
    )
    map_projection_param = (
        str(Path(get_package_share_directory("autoware_map_projection_loader")) / "config/map_projection_loader.param.yaml")
    )
    lanelet2_map_param = (
        str(Path(get_package_share_directory("autoware_map_loader")) / "config/lanelet2_map_loader.param.yaml")
    )
    ndt_param = (
        str(Path(get_package_share_directory("autoware_launch")) / "config/localization/ndt_scan_matcher/ndt_scan_matcher.param.yaml")
    )
    ekf_param = str(pkg_share / "config" / "autoware" / "ekf_localizer.param.yaml")
    pose_initializer_param = str(pkg_share / "config" / "autoware" / "pose_initializer.param.yaml")

    initialpose_to_initialize = Node(
        package="pb2025_autoware_bringup",
        executable="initialpose_to_initialize",
        name="initialpose_to_initialize",
        output="screen",
    )

    planning_test_inputs = Node(
        package="pb2025_autoware_bringup",
        executable="planning_test_inputs",
        name="planning_test_inputs",
        output="screen",
        parameters=[
            {
                "control_mode": 1,
                "input_odom_topic": "/odom",
                "use_odom_velocity": True,
                "max_odom_age": 1.0,
                "publish_perception_objects": PythonExpression(
                    ["'", LaunchConfiguration("launch_perception"), "' == 'false'"]
                ),
                "publish_obstacle_pointcloud": PythonExpression(
                    ["'", LaunchConfiguration("launch_perception"), "' == 'false'"]
                ),
                "publish_occupancy_grid": True,
                "publish_traffic_lights": True,
            }
        ],
        condition=IfCondition(LaunchConfiguration("launch_planning_test_inputs")),
    )

    pose_initializer = Node(
        package="autoware_pose_initializer",
        executable="autoware_pose_initializer_node",
        name="pose_initializer",
        output="screen",
        parameters=[
            pose_initializer_param,
            {
                "ekf_enabled": True,
                "gnss_enabled": LaunchConfiguration("use_gps"),
                "ndt_enabled": True,
                "stop_check_enabled": False,
                "yabloc_enabled": False,
                "map_height_fitter.map_loader_name": "/map/pointcloud_map_loader",
                "map_height_fitter.target": "pointcloud_map",
            },
        ],
        remappings=[
            ("yabloc_align", "/localization/pose_estimator/yabloc/initializer/yabloc_align_srv"),
            ("ndt_align", "/ndt_align_srv"),
            ("stop_check_twist", "/sensing/vehicle_velocity_converter/twist_with_covariance"),
            ("gnss_pose_cov", "/sensing/gnss/pose_with_covariance"),
            ("pose_reset", "/initialpose3d"),
            ("ekf_trigger_node", "/trigger_node"),
            ("ndt_trigger_node", "/localization/pose_estimator/trigger_node"),
            ("~/pointcloud_map", "/map/pointcloud_map"),
            ("~/partial_map_load", "/map/get_partial_pointcloud_map"),
            ("~/vector_map", "/map/vector_map"),
        ],
    )

    pointcloud_map_loader = Node(
        package="autoware_map_loader",
        executable="autoware_pointcloud_map_loader",
        name="pointcloud_map_loader",
        output="screen",
        parameters=[
            pointcloud_map_param,
            {
                "pcd_paths_or_directory": ParameterValue(
                    [[LaunchConfiguration("pointcloud_map_path")]], value_type=List[str]
                ),
                "pcd_metadata_path": LaunchConfiguration("pointcloud_map_metadata_path"),
            },
        ],
        remappings=[
            ("output/pointcloud_map", "/map/pointcloud_map"),
            ("service/get_partial_pcd_map", "/map/get_partial_pointcloud_map"),
            ("service/get_differential_pcd_map", "/map/get_differential_pointcloud_map"),
            ("service/get_selected_pcd_map", "/map/get_selected_pointcloud_map"),
        ],
    )

    lanelet_map_loader = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            str(Path(get_package_share_directory("autoware_map_loader")) / "launch/lanelet2_map_loader.launch.xml")
        ),
        condition=IfCondition(LaunchConfiguration("use_lanelet2")),
        launch_arguments={
            "lanelet2_map_loader_param_path": lanelet2_map_param,
            "lanelet2_map_path": LaunchConfiguration("lanelet2_map_path"),
            "lanelet2_map_topic": "/map/vector_map",
            "lanelet2_map_marker_topic": "/map/vector_map_marker",
        }.items(),
    )

    map_projection_loader = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            str(Path(get_package_share_directory("autoware_map_projection_loader")) / "launch/map_projection_loader.launch.xml")
        ),
        condition=IfCondition(LaunchConfiguration("use_lanelet2")),
        launch_arguments={
            "param_path": map_projection_param,
            "map_projector_info_path": LaunchConfiguration("map_projector_info_path"),
            "lanelet2_map_path": LaunchConfiguration("lanelet2_map_path"),
        }.items(),
    )

    autoware_core_launch = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(
            str(Path(autoware_launch_share) / "launch" / "autoware.launch.xml")
        ),
        launch_arguments={
            "map_path": LaunchConfiguration("map_path"),
            "vehicle_model": LaunchConfiguration("vehicle_model"),
            "sensor_model": LaunchConfiguration("sensor_model"),
            "launch_vehicle": "false",
            "launch_map": "false",
            "launch_sensing": "false",
            "launch_localization": "false",
            "launch_perception": LaunchConfiguration("launch_perception"),
            "launch_planning": LaunchConfiguration("launch_planning"),
            "launch_control": LaunchConfiguration("launch_control"),
            "launch_api": LaunchConfiguration("launch_api"),
            "launch_system": LaunchConfiguration("launch_system"),
            "perception_mode": LaunchConfiguration("perception_mode"),
            "lidar_detection_model": LaunchConfiguration("lidar_detection_model"),
            "use_traffic_light_recognition": LaunchConfiguration("use_traffic_light_recognition"),
            "use_empty_dynamic_object_publisher": LaunchConfiguration("use_empty_dynamic_object_publisher"),
            "use_irregular_object_detector": LaunchConfiguration("use_irregular_object_detector"),
            "use_low_intensity_cluster_filter": LaunchConfiguration("use_low_intensity_cluster_filter"),
            "use_perception_analytics_publisher": LaunchConfiguration("use_perception_analytics_publisher"),
            "use_detection_by_tracker": LaunchConfiguration("use_detection_by_tracker"),
            "use_object_filter": LaunchConfiguration("use_object_filter"),
            "use_object_validator": LaunchConfiguration("use_object_validator"),
            "use_multi_channel_tracker_merger": LaunchConfiguration("use_multi_channel_tracker_merger"),
            "downsample_perception_common_pointcloud": LaunchConfiguration("downsample_perception_common_pointcloud"),
            "common_downsample_voxel_size_x": LaunchConfiguration("common_downsample_voxel_size"),
            "common_downsample_voxel_size_y": LaunchConfiguration("common_downsample_voxel_size"),
            "common_downsample_voxel_size_z": LaunchConfiguration("common_downsample_voxel_size"),
            "use_obstacle_segmentation_time_series_filter": LaunchConfiguration(
                "use_obstacle_segmentation_time_series_filter"
            ),
            "planning_module_preset": LaunchConfiguration("planning_module_preset"),
            "control_module_preset": LaunchConfiguration("control_module_preset"),
            "rviz": LaunchConfiguration("rviz"),
            "use_sim_time": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map_path",
            ),
            DeclareLaunchArgument(
                "pointcloud_map_path",
            ),
            DeclareLaunchArgument("pointcloud_map_metadata_path", default_value=""),
            DeclareLaunchArgument("lanelet2_map_path"),
            DeclareLaunchArgument(
                "map_projector_info_path",
            ),
            DeclareLaunchArgument("use_lanelet2", default_value="false"),
            DeclareLaunchArgument("vehicle_model", default_value="autoware_sample_vehicle"),
            DeclareLaunchArgument("sensor_model", default_value="autoware_sample_sensor_kit"),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("use_realsense", default_value="false"),
            DeclareLaunchArgument("use_gps", default_value="true"),
            DeclareLaunchArgument("launch_perception", default_value="false"),
            DeclareLaunchArgument("launch_planning", default_value="false"),
            DeclareLaunchArgument("launch_control", default_value="false"),
            DeclareLaunchArgument("launch_api", default_value="false"),
            DeclareLaunchArgument("launch_system", default_value="false"),
            DeclareLaunchArgument("perception_mode", default_value="lidar"),
            DeclareLaunchArgument("lidar_detection_model", default_value="clustering"),
            DeclareLaunchArgument("use_traffic_light_recognition", default_value="false"),
            DeclareLaunchArgument("use_empty_dynamic_object_publisher", default_value="true"),
            DeclareLaunchArgument("use_irregular_object_detector", default_value="false"),
            DeclareLaunchArgument("use_low_intensity_cluster_filter", default_value="false"),
            DeclareLaunchArgument("use_perception_analytics_publisher", default_value="false"),
            DeclareLaunchArgument("use_detection_by_tracker", default_value="false"),
            DeclareLaunchArgument("use_object_filter", default_value="false"),
            DeclareLaunchArgument("use_object_validator", default_value="false"),
            DeclareLaunchArgument("use_multi_channel_tracker_merger", default_value="false"),
            DeclareLaunchArgument("downsample_perception_common_pointcloud", default_value="true"),
            DeclareLaunchArgument("common_downsample_voxel_size", default_value="0.10"),
            DeclareLaunchArgument("use_obstacle_segmentation_time_series_filter", default_value="false"),
            DeclareLaunchArgument("planning_module_preset", default_value="default"),
            DeclareLaunchArgument("control_module_preset", default_value="default"),
            DeclareLaunchArgument("launch_control_bridge", default_value="false"),
            DeclareLaunchArgument("launch_planning_test_inputs", default_value="false"),
            DeclareLaunchArgument(
                "ndt_points_topic",
                default_value="/sensing/lidar/top/pointcloud",
            ),
            DeclareLaunchArgument("launch_direct_livox_pointcloud", default_value="false"),
            DeclareLaunchArgument("gps_port", default_value="/dev/ttyUSB1"),
            DeclareLaunchArgument("gps_baud", default_value="115200"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [get_package_share_directory("pb2025_sensor_bringup"), "launch", "sensors.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_realsense": LaunchConfiguration("use_realsense"),
                    "use_mid360": "true",
                    "use_gps": LaunchConfiguration("use_gps"),
                    "gps_port": LaunchConfiguration("gps_port"),
                    "gps_baud": LaunchConfiguration("gps_baud"),
                    "base_frame": "base_link",
                    "livox_frame": "livox_frame",
                    "gps_frame": "gps_link",
                    "camera_frame": "camera_link",
                }.items(),
            ),
            Node(
                package="point_lio",
                executable="pointlio_mapping",
                name="point_lio",
                output="screen",
                parameters=[point_lio_param],
            ),
            Node(
                package="loam_interface",
                executable="loam_interface_node",
                name="loam_interface",
                output="screen",
                parameters=[
                    {
                        "state_estimation_topic": "aft_mapped_to_init",
                        "registered_scan_topic": "cloud_registered",
                        "odom_frame": "odom",
                        "base_frame": "base_link",
                        "lidar_frame": "livox_frame",
                    }
                ],
                remappings=[
                    ("registered_scan", "/localization/loam/registered_scan"),
                    ("lidar_odometry", "/localization/loam/lidar_odometry"),
                ],
            ),
            Node(
                package="sensor_scan_generation",
                executable="sensor_scan_generation_node",
                name="sensor_scan_generation",
                output="screen",
                parameters=[
                    {
                        "lidar_frame": "livox_frame",
                        "base_frame": "base_link",
                        "robot_base_frame": "base_link",
                    }
                ],
                remappings=[
                    ("lidar_odometry", "/localization/loam/lidar_odometry"),
                    ("registered_scan", "/localization/loam/registered_scan"),
                    ("sensor_scan", "/sensing/lidar/top/pointcloud"),
                    ("odometry", "/localization/odometry"),
                ],
            ),
            Node(
                package="pb2025_autoware_bringup",
                executable="pointcloud_to_autoware_xyzirc",
                name="perception_pointcloud_adapter",
                output="screen",
                parameters=[
                    {
                        "input_topic": "/sensing/lidar/top/pointcloud",
                        "output_topic": "/sensing/lidar/concatenated/pointcloud",
                        "default_channel": 0,
                        "default_return_type": 0,
                    }
                ],
                condition=IfCondition(LaunchConfiguration("launch_perception")),
            ),
            Node(
                package="pb2025_livox_direct",
                executable="livox_custom_to_pointcloud2",
                name="livox_custom_to_pointcloud2",
                output="screen",
                condition=IfCondition(LaunchConfiguration("launch_direct_livox_pointcloud")),
                parameters=[
                    {
                        "input_topic": "/livox/lidar",
                        "output_topic": "/sensing/lidar/top/pointcloud_direct",
                    }
                ],
            ),
            Node(
                package="pb2025_autoware_bringup",
                executable="odometry_to_pose_twist",
                name="odometry_to_pose_twist",
                output="screen",
                parameters=[
                    {
                        "input_odom_topic": "/localization/odometry",
                        "output_pose_topic": "/localization/odometry/pose_with_covariance",
                        "output_twist_topic": "/localization/odometry/twist_with_covariance",
                        "republish_frequency": 20.0,
                        "max_republish_age": 5.0,
                    }
                ],
            ),
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(
                    str(Path(get_package_share_directory("autoware_gnss_poser")) / "launch/gnss_poser.launch.xml")
                ),
                condition=IfCondition(LaunchConfiguration("use_gps")),
                launch_arguments={
                    "input_topic_fix": "/gps/fix",
                    "output_topic_gnss_pose": "/sensing/gnss/pose",
                    "output_topic_gnss_pose_cov": "/sensing/gnss/pose_with_covariance",
                    "output_topic_gnss_fixed": "/sensing/gnss/fixed",
                }.items(),
            ),
            pointcloud_map_loader,
            map_projection_loader,
            lanelet_map_loader,
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(
                    str(Path(get_package_share_directory("autoware_ndt_scan_matcher")) / "launch/ndt_scan_matcher.launch.xml")
                ),
                launch_arguments={
                    "param_file": ndt_param,
                    "input_pointcloud": LaunchConfiguration("ndt_points_topic"),
                    "input_initial_pose_topic": "/localization/ekf/pose_with_covariance",
                    "output_pose_topic": "/localization/pose_estimator/ndt_pose",
                    "output_pose_with_covariance_topic": "/localization/pose_estimator/ndt_pose_with_covariance",
                    "client_map_loader": "/map/get_differential_pointcloud_map",
                    "input_service_trigger_node": "/localization/pose_estimator/trigger_node",
                }.items(),
            ),
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(
                    str(Path(get_package_share_directory("autoware_ekf_localizer")) / "launch/ekf_localizer.launch.xml")
                ),
                launch_arguments={
                    "param_file": ekf_param,
                    "input_pose_with_cov_name": "/localization/pose_estimator/ndt_pose_with_covariance",
                    "input_twist_with_cov_name": "/localization/odometry/twist_with_covariance",
                    "output_odom_name": "/localization/kinematic_state",
                    "output_pose_name": "/localization/ekf/pose",
                    "output_pose_with_covariance_name": "/localization/ekf/pose_with_covariance",
                    "output_twist_name": "/localization/ekf/twist",
                    "output_twist_with_covariance_name": "/localization/ekf/twist_with_covariance",
                }.items(),
            ),
            pose_initializer,
            initialpose_to_initialize,
            planning_test_inputs,
            autoware_core_launch,
            GroupAction(
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            PathJoinSubstitution(
                                [
                                    get_package_share_directory("pb2025_control_bridge"),
                                    "launch",
                                    "control_to_cmd_vel.launch.py",
                                ]
                            )
                        ),
                        launch_arguments={
                            "input_topic": "/control/command/control_cmd",
                            "output_topic": "/cmd_vel",
                            "wheelbase": "0.40",
                            "max_linear_velocity": "2.0",
                            "max_angular_velocity": "0.8",
                        }.items(),
                    )
                ],
                condition=IfCondition(LaunchConfiguration("launch_control_bridge")),
            ),
        ]
    )
