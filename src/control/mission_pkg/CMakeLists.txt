cmake_minimum_required(VERSION 3.20)
project(isdc_autonomy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(drone_common REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}_core SHARED
  src/core/safety_bubble.cpp
  src/core/pursuit_controller.cpp
  src/core/failsafe_monitor.cpp
  src/core/terrain_follower.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  angles::angles
  drone_common::drone_common
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_library(${PROJECT_NAME}_components SHARED
  src/nodes/mission_controller_node.cpp
)
target_include_directories(${PROJECT_NAME}_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_components PUBLIC
  ${PROJECT_NAME}_core
  angles::angles
  diagnostic_updater::diagnostic_updater
  drone_common::drone_common
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
  ${drone_interfaces_TARGETS}
)

rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "isdc_autonomy::MissionControllerNode"
  EXECUTABLE mission_controller
)

add_executable(mock_drone src/mock_drone.cpp)
target_link_libraries(mock_drone PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
)

add_executable(twist_relay src/twist_relay.cpp)
target_link_libraries(twist_relay PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS})

add_executable(moving_obstacle src/moving_obstacle.cpp)
target_link_libraries(moving_obstacle PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  mock_drone
  twist_relay
  moving_obstacle
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_core test/test_mission_core.cpp)
  target_link_libraries(test_mission_core ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_components)
ament_package()
