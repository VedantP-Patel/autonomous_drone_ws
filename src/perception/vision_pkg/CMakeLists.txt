cmake_minimum_required(VERSION 3.20)
project(vision_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(drone_common REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 1. Pure-C++ core library (shared by nodes, plugins, and unit tests)
add_library(${PROJECT_NAME}_core SHARED
  src/core/mono_scan_builder.cpp
  src/core/optical_flow_estimators.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  drone_common::drone_common
  ${OpenCV_LIBRARIES}
  image_geometry::image_geometry
  rclcpp::rclcpp
  ${drone_interfaces_TARGETS}
)

# 2. pluginlib backend library (NEVER linked directly by DetectorNode; loaded via ClassLoader)
add_library(${PROJECT_NAME}_plugins SHARED
  src/plugins/gazebo_color_detector.cpp
  src/plugins/floor_seam_detector.cpp
  src/plugins/yolo_onnx_detector.cpp
)
target_include_directories(${PROJECT_NAME}_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_plugins PUBLIC
  ${PROJECT_NAME}_core
  drone_common::drone_common
  ${OpenCV_LIBRARIES}
  pluginlib::pluginlib
  rclcpp::rclcpp
  ${drone_interfaces_TARGETS}
)
pluginlib_export_plugin_description_file(vision_pkg plugins.xml)

# 3. Composable component nodes + auto-generated standalone executables
add_library(${PROJECT_NAME}_components SHARED
  src/nodes/detector_node.cpp
  src/nodes/front_flow_node.cpp
  src/nodes/downward_vision_node.cpp
)
target_include_directories(${PROJECT_NAME}_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_components PUBLIC
  ${PROJECT_NAME}_core
  angles::angles
  cv_bridge::cv_bridge
  diagnostic_updater::diagnostic_updater
  drone_common::drone_common
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  image_geometry::image_geometry
  ${nav_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
)

rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "vision_pkg::DetectorNode"
  EXECUTABLE detector_node
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "vision_pkg::FrontFlowNode"
  EXECUTABLE front_flow_node
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "vision_pkg::DownwardVisionNode"
  EXECUTABLE downward_vision_node
)

# 3. Remaining standalone executables
add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_executable(obstacle_manager src/nodes/obstacle_manager.cpp)
target_link_libraries(obstacle_manager PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_plugins
  ${PROJECT_NAME}_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  camera_node
  obstacle_manager
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch models
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vision_core test/test_vision_core.cpp)
  target_link_libraries(test_vision_core ${PROJECT_NAME}_plugins)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_plugins ${PROJECT_NAME}_components)
ament_package()
