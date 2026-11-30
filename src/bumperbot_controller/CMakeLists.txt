cmake_minimum_required(VERSION 3.5)
project(bumperbot_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(gazebo_msgs REQUIRED)

include_directories(include)

add_executable(simple_controller src/simple_controller.cpp)
ament_target_dependencies(simple_controller
  rclcpp geometry_msgs sensor_msgs nav_msgs tf2 tf2_ros)

add_executable(noisy_controller src/noisy_controller.cpp)
ament_target_dependencies(noisy_controller
  rclcpp geometry_msgs sensor_msgs nav_msgs tf2 tf2_ros)

add_executable(perturbation_node src/perturbation_node.cpp)
ament_target_dependencies(perturbation_node rclcpp geometry_msgs)

add_executable(ground_truth_node src/ground_truth_node.cpp)
ament_target_dependencies(ground_truth_node
  rclcpp gazebo_msgs nav_msgs geometry_msgs tf2 tf2_ros)

add_executable(pose_bridge src/pose_bridge.cpp)
ament_target_dependencies(pose_bridge
  rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

install(DIRECTORY include DESTINATION include)

install(TARGETS
  simple_controller
  noisy_controller
  perturbation_node
  ground_truth_node
  pose_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  tools/drive_path.py
  tools/push_test.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
