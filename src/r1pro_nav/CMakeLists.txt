cmake_minimum_required(VERSION 3.8)
project(r1pro_nav)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install runtime assets
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY params DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz   DESTINATION share/${PROJECT_NAME})
install(DIRECTORY maps   DESTINATION share/${PROJECT_NAME} OPTIONAL)

# Python entry points (goto / goto_sequence / save_waypoint)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  r1pro_nav/goto_waypoint.py
  r1pro_nav/goto_sequence.py
  r1pro_nav/save_waypoint.py
  DESTINATION lib/${PROJECT_NAME}
)

# Give executables clean names (so users run `ros2 run r1pro_nav goto kitchen`)
install(PROGRAMS
  r1pro_nav/goto_waypoint.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME goto
)
install(PROGRAMS
  r1pro_nav/goto_sequence.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME goto_sequence
)
install(PROGRAMS
  r1pro_nav/save_waypoint.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME save_waypoint
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
