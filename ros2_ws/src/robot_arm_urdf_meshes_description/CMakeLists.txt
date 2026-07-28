cmake_minimum_required(VERSION 3.8)
project(robot_arm_urdf_meshes_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Reemplaza a catkin por ament_cmake
find_package(ament_cmake REQUIRED)

# Instala las carpetas de recursos en el directorio share de ROS 2
install(
  DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*"
)

# Macro obligatoria de ROS 2 para cerrar el paquete
ament_package()
