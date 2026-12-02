cmake_minimum_required(VERSION 3.16)
project(social_nav_baselines)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(social_nav_msgs REQUIRED)
find_package(social_nav_plugins REQUIRED)

set(dependencies rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_util nav_msgs
  geometry_msgs tf2_ros social_nav_msgs social_nav_plugins)

# ORCA velocity computation (no ROS).
add_library(orca SHARED src/orca.cpp)
target_include_directories(orca PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

# Nav2 controller plugin social_nav_baselines::OrcaController.
add_library(orca_controller SHARED src/orca_controller.cpp)
target_link_libraries(orca_controller orca)
ament_target_dependencies(orca_controller ${dependencies})
pluginlib_export_plugin_description_file(nav2_core orca_controller_plugin.xml)

install(TARGETS orca orca_controller ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES orca_controller_plugin.xml DESTINATION share/${PROJECT_NAME})
# TEB / MP-TEB: /people -> /obstacles (constant velocity, or Social GAN predictions; needs torch).
install(PROGRAMS scripts/people_obstacles.py DESTINATION lib/${PROJECT_NAME} RENAME people_obstacles)
install(DIRECTORY sgan DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_orca test/test_orca.cpp)
  target_link_libraries(test_orca orca)
endif()

ament_export_include_directories(include)
ament_export_dependencies(${dependencies})
ament_package()
