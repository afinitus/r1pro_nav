cmake_minimum_required(VERSION 3.8)
project(r1pro_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY launch   DESTINATION share/${PROJECT_NAME})
install(DIRECTORY sessions DESTINATION share/${PROJECT_NAME})
install(DIRECTORY systemd  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz     DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts  DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  r1pro_bringup/battery_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME battery_gate
)
install(PROGRAMS
  r1pro_bringup/chassis_init.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME chassis_init
)

ament_package()
