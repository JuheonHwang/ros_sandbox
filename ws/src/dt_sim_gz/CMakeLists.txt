cmake_minimum_required(VERSION 3.8)
project(dt_sim_gz)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # CONFIGURE_DEPENDS: 테스트 파일이 추가/삭제되면 다음 빌드에서 자동으로 재구성된다.
  file(GLOB _dt_sim_gz_tests CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.py)
  if(_dt_sim_gz_tests)
    find_package(ament_cmake_pytest REQUIRED)
    foreach(_t ${_dt_sim_gz_tests})
      get_filename_component(_n ${_t} NAME_WE)
      ament_add_pytest_test(${_n} ${_t})
    endforeach()
  endif()
endif()

ament_package()
