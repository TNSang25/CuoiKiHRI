cmake_minimum_required(VERSION 3.8)
project(hri_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(cmd_vel_mux src/cmd_vel_mux.cpp)
target_compile_features(cmd_vel_mux PRIVATE cxx_std_17)
ament_target_dependencies(cmd_vel_mux rclcpp geometry_msgs sensor_msgs std_msgs tf2 tf2_ros)

add_executable(wheel_joint_states src/wheel_joint_states.cpp)
target_compile_features(wheel_joint_states PRIVATE cxx_std_17)
ament_target_dependencies(wheel_joint_states rclcpp sensor_msgs)

install(TARGETS cmd_vel_mux wheel_joint_states DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/teleop_keyboard scripts/estop scripts/save_map scripts/send_goal
  DESTINATION lib/${PROJECT_NAME})

ament_package()
