cmake_minimum_required(VERSION 3.8)
project(lerobot_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Include directories
include_directories(include)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(move_demo src/move_demo.cpp)
ament_target_dependencies(move_demo rclcpp trajectory_msgs)
install(TARGETS move_demo DESTINATION lib/${PROJECT_NAME})

# Object detection node
add_executable(object_detection src/object_detection.cpp)
ament_target_dependencies(object_detection
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_transport
  OpenCV
)
install(TARGETS object_detection DESTINATION lib/${PROJECT_NAME})

# Grasp planner node (combines perception, planning, execution)
add_executable(grasp_planner src/grasp_planner.cpp)
ament_target_dependencies(grasp_planner
  rclcpp
  sensor_msgs
  geometry_msgs
  moveit_ros_planning_interface
  trajectory_msgs
)
install(TARGETS grasp_planner DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch config include
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
