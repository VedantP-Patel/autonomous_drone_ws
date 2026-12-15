cmake_minimum_required(VERSION 3.20)
project(tracking_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(drone_common REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME}_core SHARED
  src/core/track_manager.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  ${OpenCV_LIBRARIES}
  ${drone_interfaces_TARGETS}
)

add_library(${PROJECT_NAME}_components SHARED
  src/tracker_node.cpp
)
target_include_directories(${PROJECT_NAME}_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_components PUBLIC
  ${PROJECT_NAME}_core
  diagnostic_updater::diagnostic_updater
  drone_common::drone_common
  ${drone_interfaces_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
)

rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "tracking_pkg::TrackerNode"
  EXECUTABLE tracker_node
)

add_executable(collision_predictor src/collision_predictor.cpp)
target_link_libraries(collision_predictor PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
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
  collision_predictor
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tracker test/test_tracker.cpp)
  target_link_libraries(test_tracker ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_components)
ament_package()
