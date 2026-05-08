cmake_minimum_required(VERSION 3.8)
project(navixbot_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(twist_mux_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)




ament_python_install_package(${PROJECT_NAME})

add_executable(trajectory_drawer src/trajectory_drawer.cpp)
ament_target_dependencies(trajectory_drawer rclcpp nav_msgs geometry_msgs)

add_executable(trajectory_drawer_real_robot src/trajectory_drawer_real_robot.cpp)
ament_target_dependencies(trajectory_drawer_real_robot rclcpp nav_msgs geometry_msgs)

add_executable(safety_stop src/safety_stop.cpp)
ament_target_dependencies(safety_stop rclcpp std_msgs sensor_msgs twist_mux_msgs rclcpp_action visualization_msgs)

add_executable(planner_time src/planner_time.cpp)
ament_target_dependencies(planner_time
  rclcpp 
  rclcpp_action 
  geometry_msgs 
  nav2_msgs
)

add_executable(nav_monitor src/nav_monitor.cpp)
ament_target_dependencies(nav_monitor
  rclcpp 
  nav_msgs 
  tf2 
  tf2_ros 
  geometry_msgs
)

add_executable(slam_localization_fix src/slam_localization_fix.cpp)

ament_target_dependencies(slam_localization_fix
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

install(TARGETS
  trajectory_drawer
  trajectory_drawer_real_robot
  safety_stop
  planner_time
  nav_monitor
  slam_localization_fix
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  ${PROJECT_NAME}/trajectory_drawer.py
  ${PROJECT_NAME}/trajectory_drawer_real_robot.py
  ${PROJECT_NAME}/safety_stop.py
  ${PROJECT_NAME}/map_to_base_footprint_transform.py
  ${PROJECT_NAME}/expose_map_base_footprint.py
  ${PROJECT_NAME}/path_evaulator.py
  ${PROJECT_NAME}/planner_time.py


  DESTINATION lib/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)

  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
