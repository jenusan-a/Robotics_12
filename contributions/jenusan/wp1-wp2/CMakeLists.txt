cmake_minimum_required(VERSION 3.8)
project(parking_lot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds config scripts models urdf parking_system
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES README.md requirements.txt DESTINATION share/${PROJECT_NAME})
install(PROGRAMS run_sim.sh DESTINATION share/${PROJECT_NAME})

ament_package()
