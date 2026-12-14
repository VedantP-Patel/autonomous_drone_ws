cmake_minimum_required(VERSION 3.20)
project(tracking_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(drone_interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(tracker_node src/tracker_node.cpp)
target_link_libraries(tracker_node PUBLIC
  rclcpp::rclcpp
  ${OpenCV_LIBRARIES}
  ${drone_interfaces_TARGETS}
)

add_executable(collision_predictor src/collision_predictor.cpp)
target_link_libraries(collision_predictor PUBLIC
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

install(TARGETS
  tracker_node
  collision_predictor
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
