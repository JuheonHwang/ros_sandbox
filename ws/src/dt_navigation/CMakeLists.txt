cmake_minimum_required(VERSION 3.8)
project(dt_navigation)

find_package(ament_cmake REQUIRED)

# config/, launch/ 는 Opus 가 채운다 (없으면 configure 단계에서 실패하는 것이 의도된 동작)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

# Python 스크립트는 lib/<pkg> 에 설치 -> launch 의 Node(package=..., executable='exploration_monitor.py')
install(PROGRAMS scripts/exploration_monitor.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
