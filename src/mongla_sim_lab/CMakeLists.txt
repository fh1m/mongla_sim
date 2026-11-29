cmake_minimum_required(VERSION 3.8)
project(mongla_sim_lab)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/lab scripts/serve_viewer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME lab COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_lab.py)
  add_test(NAME operator_contract COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_operator_contract.py)
endif()

ament_package()
