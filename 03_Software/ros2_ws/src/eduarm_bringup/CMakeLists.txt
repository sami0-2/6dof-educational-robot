cmake_minimum_required(VERSION 3.8)
project(eduarm_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/demo_trajectory.py scripts/hanoi_task.py scripts/record_gazebo_video.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
