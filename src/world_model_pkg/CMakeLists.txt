cmake_minimum_required(VERSION 3.20)
project(world_model_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(world_model_node src/world_model_node.cpp)
target_link_libraries(world_model_node PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  Eigen3::Eigen
)

add_executable(occupancy_manager src/occupancy_manager.cpp)
target_link_libraries(occupancy_manager PUBLIC
  rclcpp::rclcpp
  ${OpenCV_LIBRARIES}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
  tf2_geometry_msgs::tf2_geometry_msgs
  angles::angles
)

install(TARGETS
  world_model_node
  occupancy_manager
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
