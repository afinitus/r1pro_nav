cmake_minimum_required(VERSION 3.8)
project(r1pro_odometry)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  r1pro_odometry/swerve_odom_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME swerve_odom
)

ament_package()
