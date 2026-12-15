cmake_minimum_required(VERSION 3.20)
project(system_tests)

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

add_executable(mission_test src/mission_test.cpp)
target_link_libraries(mission_test PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(obstacle_test src/obstacle_test.cpp)
target_link_libraries(obstacle_test PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(battery_test src/battery_test.cpp)
target_link_libraries(battery_test PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${drone_interfaces_TARGETS}
)

add_executable(failsafe_test src/failsafe_test.cpp)
target_link_libraries(failsafe_test PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
)

install(TARGETS
  mission_test
  obstacle_test
  battery_test
  failsafe_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
