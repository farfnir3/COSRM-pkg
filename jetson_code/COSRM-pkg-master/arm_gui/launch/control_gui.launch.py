from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("stm32_serial"), "config", "config.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=config),
        Node(package="stm32_serial", executable="motor_angle_set", output="screen",
             parameters=[{"config_file": LaunchConfiguration("config_file")}]),
        Node(package="arm_gui", executable="arm_gui", output="screen"),
    ])
