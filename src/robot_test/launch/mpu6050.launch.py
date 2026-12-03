from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bus", default_value="1"),
        DeclareLaunchArgument("address", default_value="0x68"),
        Node(
            package="robot_test",
            executable="mpu6050_node.py",
            output="screen",
            parameters=[{
                "bus": ParameterValue(LaunchConfiguration("bus"), value_type=int),
                "address": ParameterValue(LaunchConfiguration("address"), value_type=str),
            }],
        ),
        Node(
            package="robot_test",
            executable="imu_visualizer.py",
            output="screen",
            parameters=[{"simulate_imu": False, "imu_topic": "/imu/data"}],
        ),
    ])
