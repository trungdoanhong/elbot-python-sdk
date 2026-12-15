cmake_minimum_required(VERSION 3.16)
project(elbot_s5_moveit_config)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(elbot_moveit)
install(DIRECTORY config launch scripts examples DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
ament_package()
