cmake_minimum_required(VERSION 3.20)
project(world_model_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(drone_common REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME}_core SHARED
  src/core/log_odds_grid.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  drone_common::drone_common
  ${OpenCV_LIBRARIES}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_library(${PROJECT_NAME}_components SHARED
  src/occupancy_manager.cpp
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
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "world_model_pkg::OccupancyManager"
  EXECUTABLE occupancy_manager
)

add_executable(world_model_node src/world_model_node.cpp)
target_link_libraries(world_model_node PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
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
  world_model_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_log_odds_grid test/test_log_odds_grid.cpp)
  target_link_libraries(test_log_odds_grid ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_components)
ament_package()
