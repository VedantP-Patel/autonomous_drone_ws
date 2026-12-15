cmake_minimum_required(VERSION 3.20)
project(navigation_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(drone_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(image_geometry REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME}_components SHARED
  src/distance_fusion_node.cpp
  src/state_estimator.cpp
  src/local_map_builder.cpp
)
target_link_libraries(${PROJECT_NAME}_components PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  drone_common::drone_common
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  angles::angles
  image_geometry::image_geometry
)

rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "navigation_pkg::DistanceFusionNode"
  EXECUTABLE distance_fusion_node
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "navigation_pkg::StateEstimator"
  EXECUTABLE state_estimator
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "navigation_pkg::LocalMapBuilder"
  EXECUTABLE local_map_builder
)

add_executable(path_executor src/path_executor.cpp)
target_link_libraries(path_executor PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
)

install(TARGETS
  ${PROJECT_NAME}_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  path_executor
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_libraries(${PROJECT_NAME}_components)
ament_package()
