cmake_minimum_required(VERSION 3.8)
project(mongla_sim_worlds)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/course_catalog DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(archive_courses test/test_archive_courses.py)
endif()

ament_package()
