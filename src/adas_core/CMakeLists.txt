cmake_minimum_required(VERSION 3.8)
project(adas_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(adas_msgs REQUIRED)

add_executable(speed_publisher src/speed_publisher.cpp)
ament_target_dependencies(speed_publisher rclcpp std_msgs)

add_executable(speed_monitor src/speed_monitor.cpp)
ament_target_dependencies(speed_monitor rclcpp std_msgs)

add_executable(track_publisher src/track_publisher.cpp)
ament_target_dependencies(track_publisher rclcpp adas_msgs)

add_executable(risk_evaluator src/risk_evaluator.cpp)
ament_target_dependencies(risk_evaluator rclcpp adas_msgs)

add_executable(qos_sensor_pub src/qos_sensor_pub.cpp)
ament_target_dependencies(qos_sensor_pub rclcpp adas_msgs)

add_executable(qos_sensor_sub src/qos_sensor_sub.cpp)
ament_target_dependencies(qos_sensor_sub rclcpp adas_msgs)

install(TARGETS
  speed_publisher
  speed_monitor
  track_publisher
  risk_evaluator
  qos_sensor_pub
  qos_sensor_sub
  DESTINATION lib/${PROJECT_NAME}
)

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

ament_package()
