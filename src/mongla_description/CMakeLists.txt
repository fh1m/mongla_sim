cmake_minimum_required(VERSION 3.16)
project(mongla_description NONE)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(mesh_dir ${CMAKE_CURRENT_BINARY_DIR}/meshes)
set(meshes ${mesh_dir}/fairing_fore.stl ${mesh_dir}/fairing_aft.stl
           ${mesh_dir}/shroud.stl ${mesh_dir}/rotor.stl)
add_custom_command(OUTPUT ${meshes}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/model/make_meshes.py ${mesh_dir}
  DEPENDS model/make_meshes.py VERBATIM)
add_custom_target(proxy_meshes ALL DEPENDS ${meshes})
install(FILES ${meshes} DESTINATION share/${PROJECT_NAME}/meshes)
install(DIRECTORY model urdf launch rviz DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS model/rotor_demo.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_test(NAME description_geometry
    COMMAND ${Python3_EXECUTABLE} -B -m unittest discover -s test
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()
ament_package()
