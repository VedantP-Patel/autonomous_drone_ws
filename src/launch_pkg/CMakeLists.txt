cmake_minimum_required(VERSION 3.20)
project(launch_pkg)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
