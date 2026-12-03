from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("simulate_imu", default_value="true"),
        DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
        Node(
            package="robot_test",
            executable="imu_visualizer.py",
            output="screen",
            parameters=[{
                "simulate_imu": ParameterValue(
                    LaunchConfiguration("simulate_imu"), value_type=bool
                ),
                "imu_topic": ParameterValue(
                    LaunchConfiguration("imu_topic"), value_type=str
                ),
            }],
        ),
    ])
