cmake_minimum_required(VERSION 3.8)
project(adas_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0)

add_executable(synthetic_road_pub src/synthetic_road_pub.cpp)
ament_target_dependencies(synthetic_road_pub
  rclcpp std_msgs sensor_msgs cv_bridge image_transport)
target_link_libraries(synthetic_road_pub ${OpenCV_LIBS})

add_executable(canny_edge_node src/canny_edge_node.cpp)
ament_target_dependencies(canny_edge_node
  rclcpp sensor_msgs cv_bridge image_transport)
target_link_libraries(canny_edge_node ${OpenCV_LIBS})

add_executable(gst_camera_node src/gst_camera_node.cpp)
target_include_directories(gst_camera_node SYSTEM PRIVATE ${GST_INCLUDE_DIRS})
ament_target_dependencies(gst_camera_node
  rclcpp std_msgs sensor_msgs cv_bridge image_transport)
target_link_libraries(gst_camera_node ${OpenCV_LIBS} ${GST_LIBRARIES})

install(TARGETS
  synthetic_road_pub
  canny_edge_node
  gst_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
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
