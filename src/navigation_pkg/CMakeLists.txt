cmake_minimum_required(VERSION 3.20)
project(navigation_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)

add_executable(distance_fusion_node src/distance_fusion_node.cpp)
target_link_libraries(distance_fusion_node PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(state_estimator src/state_estimator.cpp)
target_link_libraries(state_estimator PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

add_executable(local_map_builder src/local_map_builder.cpp)
target_link_libraries(local_map_builder PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(path_executor src/path_executor.cpp)
target_link_libraries(path_executor PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

install(TARGETS
  distance_fusion_node
  state_estimator
  local_map_builder
  path_executor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
