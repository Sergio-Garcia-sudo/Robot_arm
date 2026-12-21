cmake_minimum_required(VERSION 3.8)
project(robot_arm_operation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rviz_visual_tools REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(robot_arm_interfaces REQUIRED)

include_directories(include)

add_executable(robot_model_ik src/robot_model_ik.cpp)
add_executable(planning_scene src/planning_scene.cpp)
add_executable(motion_planning src/motion_planning.cpp)
add_executable(motion_planning_service src/motion_planning_service.cpp)
add_executable(moveit_planning_service src/moveit_planning_service.cpp)

target_link_libraries(robot_model_ik ${moveit_core_LIBRARIES})
target_link_libraries(planning_scene ${moveit_core_LIBRARIES})
target_link_libraries(motion_planning ${moveit_core_LIBRARIES})
target_link_libraries(motion_planning_service ${moveit_core_LIBRARIES})
target_link_libraries(moveit_planning_service ${moveit_core_LIBRARIES})

ament_target_dependencies(robot_model_ik rclcpp moveit_core moveit_ros_planning)
ament_target_dependencies(planning_scene rclcpp moveit_core moveit_ros_planning geometry_msgs moveit_msgs rviz_visual_tools)
ament_target_dependencies(motion_planning rclcpp moveit_core moveit_ros_planning moveit_msgs rviz_visual_tools moveit_ros_planning_interface shape_msgs pluginlib moveit_visual_tools)
ament_target_dependencies(motion_planning_service rclcpp moveit_core moveit_ros_planning moveit_msgs rviz_visual_tools moveit_ros_planning_interface shape_msgs pluginlib moveit_visual_tools robot_arm_interfaces)
ament_target_dependencies(moveit_planning_service rclcpp moveit_core moveit_ros_planning moveit_msgs moveit_ros_planning_interface robot_arm_interfaces)

install(TARGETS robot_model_ik planning_scene motion_planning motion_planning_service moveit_planning_service
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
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
