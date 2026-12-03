import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    with open(os.path.join(get_package_share_directory('jetson_amr'), 'urdf', 'robot.urdf')) as f:
        description = f.read()
    args = {'imu_executable':'imu_node', 'imu_topic':'/imu/data', 'lidar_config':'/ws/src/ydlidar_ros2_driver/params/X2.yaml', 'start_motor':'false', 'start_odom':'true'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k,v in args.items()] + [
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description':description}], output='screen'),
        Node(package='robot_test', executable=LaunchConfiguration('imu_executable'), output='screen'),
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node', name='ydlidar_ros2_driver_node', parameters=[LaunchConfiguration('lidar_config')], output='screen'),
        Node(package='jetson_amr', executable='odom_node.py', parameters=[{'imu_topic':LaunchConfiguration('imu_topic')}], condition=IfCondition(LaunchConfiguration('start_odom')), output='screen'),
        Node(package='motor_control', executable='motor_node', condition=IfCondition(LaunchConfiguration('start_motor')), output='screen')])
