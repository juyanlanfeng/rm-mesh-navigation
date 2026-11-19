cmake_minimum_required(VERSION 3.16)
project(meshnav_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mbf_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(dependencies
  ament_index_cpp
  behaviortree_cpp_v3
  geometry_msgs
  mbf_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
)

add_library(meshnav_runtime SHARED src/mbf_gateway.cpp)
target_include_directories(meshnav_runtime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(meshnav_runtime PUBLIC cxx_std_17)
ament_target_dependencies(meshnav_runtime ${dependencies})
target_link_libraries(meshnav_runtime nlohmann_json::nlohmann_json)

add_library(meshnav_bt_nodes SHARED
  plugins/action/validate_goal.cpp
  plugins/action/compute_mesh_path.cpp
  plugins/action/truncate_path.cpp
  plugins/action/monitor_remaining_path.cpp
  plugins/action/follow_mesh_path.cpp
  plugins/action/stop_and_drain.cpp
  plugins/action/wait_retry.cpp
  plugins/condition/goal_unchanged.cpp
  plugins/control/retry_recoverable.cpp
)
target_compile_features(meshnav_bt_nodes PUBLIC cxx_std_17)
ament_target_dependencies(meshnav_bt_nodes ${dependencies})
target_link_libraries(meshnav_bt_nodes meshnav_runtime)

add_executable(meshnav_navigator src/meshnav_navigator.cpp)
target_compile_features(meshnav_navigator PUBLIC cxx_std_17)
ament_target_dependencies(meshnav_navigator ${dependencies})
target_link_libraries(meshnav_navigator meshnav_bt_nodes meshnav_runtime)
set_target_properties(meshnav_navigator PROPERTIES
  INSTALL_RPATH "$ORIGIN"
  BUILD_RPATH "$ORIGIN"
)

add_executable(cmd_vel_adapter src/cmd_vel_publisher.cpp)
target_compile_features(cmd_vel_adapter PRIVATE cxx_std_17)
ament_target_dependencies(cmd_vel_adapter geometry_msgs rcl_interfaces rclcpp)

install(TARGETS meshnav_navigator cmd_vel_adapter meshnav_runtime meshnav_bt_nodes
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(real_navigation test
    TIMEOUT 300
    ENV NAVIGATOR_CPP_EXECUTABLE=$<TARGET_FILE:meshnav_navigator>
        ROS_LOCALHOST_ONLY=1)
endif()

ament_package()
