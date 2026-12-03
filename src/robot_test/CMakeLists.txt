cmake_minimum_required(VERSION 3.5)
project(robot_test LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/imu_visualizer.py scripts/mpu6050_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf rviz DESTINATION share/${PROJECT_NAME})
ament_package()
