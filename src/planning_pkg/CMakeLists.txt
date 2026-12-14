cmake_minimum_required(VERSION 3.20)
project(planning_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(behavior_manager src/behavior_manager.cpp)
target_link_libraries(behavior_manager PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
)

add_executable(avoidance_planner src/avoidance_planner.cpp)
target_link_libraries(avoidance_planner PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
)

add_executable(path_planner src/path_planner.cpp)
target_link_libraries(path_planner PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

install(TARGETS
  behavior_manager
  avoidance_planner
  path_planner
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
