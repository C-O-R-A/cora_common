cmake_minimum_required(VERSION 3.8)
project(cora_robot_info)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(yaml-cpp REQUIRED)

ament_python_install_package(cora_robot_info)
install(DIRECTORY include/
  DESTINATION include/
)

ament_export_include_directories(include)
ament_export_dependencies(yaml-cpp)
ament_package()
