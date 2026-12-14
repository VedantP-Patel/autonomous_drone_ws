cmake_minimum_required(VERSION 3.20)
project(isdc_autonomy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(angles REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(drone_interfaces REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(mission_controller src/mission_controller.cpp)
target_link_libraries(mission_controller PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  angles::angles
  Eigen3::Eigen
  ${drone_interfaces_TARGETS}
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

install(TARGETS
  mission_controller
  mock_drone
  twist_relay
  moving_obstacle
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

