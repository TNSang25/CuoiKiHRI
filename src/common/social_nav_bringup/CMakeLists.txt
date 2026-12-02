cmake_minimum_required(VERSION 3.16)
project(social_nav_bringup)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
# Python module social_nav_bringup.robot_profile: TurtleBot 4 tuning used by both launch files.
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config rviz DESTINATION share/${PROJECT_NAME})
ament_package()
