cmake_minimum_required(VERSION 3.8)
project(fanan_mtc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(test_movegroup src/test_movegroup.cpp)
ament_target_dependencies(test_movegroup
  rclcpp
  moveit_ros_planning_interface
)

add_executable(test_gripper src/test_gripper.cpp)
ament_target_dependencies(test_gripper
  rclcpp
  moveit_ros_planning_interface
)

add_executable(hybrid_pick_place src/hybrid_pick_place.cpp)
ament_target_dependencies(hybrid_pick_place
  rclcpp
  moveit_ros_planning_interface
)

add_executable(hybrid_pick_place_scene src/hybrid_pick_place_scene.cpp)
ament_target_dependencies(hybrid_pick_place_scene
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  geometry_msgs
)
add_executable(mtc_pick_place_basic src/mtc_pick_place_basic.cpp)

ament_target_dependencies(mtc_pick_place_basic
  rclcpp
  moveit_task_constructor_core
  moveit_task_constructor_msgs
  moveit_ros_planning_interface
  moveit_msgs
)

add_executable(add_scene src/add_scene.cpp)

ament_target_dependencies(add_scene
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  geometry_msgs
)
add_executable(mtc_pick_place_loop src/mtc_pick_place_loop.cpp)

ament_target_dependencies(mtc_pick_place_loop
  rclcpp
  moveit_task_constructor_core
  moveit_task_constructor_msgs
  moveit_ros_planning_interface
  moveit_msgs
  shape_msgs
  geometry_msgs
)
add_executable(simple_pick_place src/simple_pick_place.cpp)
ament_target_dependencies(simple_pick_place
  rclcpp
  moveit_task_constructor_core
  moveit_task_constructor_msgs
  moveit_ros_planning_interface
  geometry_msgs
  moveit_msgs
)

install(TARGETS
  test_movegroup
  test_gripper
  hybrid_pick_place
  hybrid_pick_place_scene
  simple_pick_place
  mtc_pick_place_basic
  add_scene
  mtc_pick_place_loop
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()