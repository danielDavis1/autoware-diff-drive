from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("input_topic", default_value="/control/command/control_cmd"),
            DeclareLaunchArgument("output_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("wheelbase", default_value="0.55"),
            DeclareLaunchArgument("max_linear_velocity", default_value="1.0"),
            DeclareLaunchArgument("max_angular_velocity", default_value="0.8"),
            Node(
                package="pb2025_control_bridge",
                executable="control_to_cmd_vel",
                name="control_to_cmd_vel",
                output="screen",
                parameters=[
                    {
                        "input_topic": LaunchConfiguration("input_topic"),
                        "output_topic": LaunchConfiguration("output_topic"),
                        "wheelbase": LaunchConfiguration("wheelbase"),
                        "max_linear_velocity": LaunchConfiguration("max_linear_velocity"),
                        "max_angular_velocity": LaunchConfiguration("max_angular_velocity"),
                    }
                ],
            ),
        ]
    )
