cmake_minimum_required(VERSION 3.20)
project(vision_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(image_geometry REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node PUBLIC
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_executable(detector_node src/detector_node.cpp)
target_link_libraries(detector_node PUBLIC
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${OpenCV_LIBRARIES}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  image_geometry::image_geometry
)

add_executable(front_flow_node src/front_flow_node.cpp)
target_link_libraries(front_flow_node PUBLIC
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${OpenCV_LIBRARIES}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  angles::angles
  image_geometry::image_geometry
  Eigen3::Eigen
)

add_executable(downward_vision_node src/downward_vision_node.cpp)
target_link_libraries(downward_vision_node PUBLIC
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${OpenCV_LIBRARIES}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  image_geometry::image_geometry
  Eigen3::Eigen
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
  front_flow_node
  downward_vision_node
  obstacle_manager
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
