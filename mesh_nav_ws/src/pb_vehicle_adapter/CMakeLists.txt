cmake_minimum_required(VERSION 3.16)
project(pb_vehicle_adapter)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(mbf_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(meshnav_navigator src/meshnav_navigator.cpp)
target_compile_features(meshnav_navigator PRIVATE cxx_std_17)
target_compile_options(meshnav_navigator PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(meshnav_navigator
  rclcpp rclcpp_action geometry_msgs nav_msgs mbf_msgs std_msgs std_srvs)
target_link_libraries(meshnav_navigator nlohmann_json::nlohmann_json)
install(TARGETS meshnav_navigator DESTINATION lib/${PROJECT_NAME})

# 速度适配器保持 Python 实现；原 Python navigator 保留作迁移对照。
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/pb_cmd_vel_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(python_regressions test/test_meshnav_navigator.py)
  ament_add_pytest_test(velocity_regressions test/test_cmd_vel_adapter.py)
  ament_add_pytest_test(navigator_port test/test_navigator_port.py
    TIMEOUT 180
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV NAVIGATOR_CPP_EXECUTABLE=$<TARGET_FILE:meshnav_navigator> ROS_LOCALHOST_ONLY=1)
endif()

ament_package()
