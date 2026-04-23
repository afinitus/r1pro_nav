cmake_minimum_required(VERSION 3.8)
project(r1pro_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY urdf     DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config   DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch   DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes   DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  r1pro_description/joint_state_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME joint_state_bridge
)

ament_package()
