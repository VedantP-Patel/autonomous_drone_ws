cmake_minimum_required(VERSION 3.20)
project(vision_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)

add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_executable(detector_node src/detector_node.cpp)
target_link_libraries(detector_node PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(obstacle_manager src/obstacle_manager.cpp)
target_link_libraries(obstacle_manager PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

install(TARGETS
  camera_node
  detector_node
  obstacle_manager
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
