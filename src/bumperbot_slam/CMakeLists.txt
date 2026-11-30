cmake_minimum_required(VERSION 3.8)
project(bumperbot_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS tools/save_map.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
