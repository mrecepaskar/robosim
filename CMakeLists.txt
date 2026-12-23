cmake_minimum_required(VERSION 3.22)
project(robosim VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra)

find_package(gz-sim8 REQUIRED)
find_package(gz-common5 REQUIRED COMPONENTS graphics geospatial)

add_library(robosim_core SHARED src/core.cpp src/gz_backend.cpp src/lidar.cpp src/mesh.cpp src/rays.cpp src/terrain.cpp)
target_include_directories(robosim_core PUBLIC include)
target_link_libraries(robosim_core PRIVATE gz-sim8::core gz-common5::graphics gz-common5::geospatial)
# Only the C interface is exported.
target_link_options(robosim_core PRIVATE
  "LINKER:--version-script=${CMAKE_SOURCE_DIR}/src/exports.map")
set_target_properties(robosim_core PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

# Systems for models, loaded by the name in their SDF.
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(robosim-aircraft SHARED src/flight/aircraft.cpp)
target_link_libraries(robosim-aircraft PRIVATE gz-sim8::core gz-plugin2::register)
set_target_properties(robosim-aircraft PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins)

add_executable(robosim-headless apps/headless.c)
target_link_libraries(robosim-headless robosim_core m)

enable_testing()
add_executable(core_test tests/core_test.c)
target_link_libraries(core_test robosim_core m)
add_test(NAME core COMMAND core_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(core PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_core_test;GZ_IP=127.0.0.1")

add_executable(edit_test tests/edit_test.c)
target_link_libraries(edit_test robosim_core m)
add_test(NAME edit COMMAND edit_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/saved.sdf)
set_tests_properties(edit PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_edit_test;GZ_IP=127.0.0.1")

add_executable(mesh_test tests/mesh_test.c)
target_link_libraries(mesh_test robosim_core m)
add_test(NAME mesh COMMAND mesh_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_SOURCE_DIR}/tests/cube.obj)
set_tests_properties(mesh PROPERTIES TIMEOUT 40)

add_executable(light_test tests/light_test.c)
target_link_libraries(light_test robosim_core m)
add_test(NAME light COMMAND light_test ${CMAKE_SOURCE_DIR}/tests/lights.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/saved_lights.sdf)
set_tests_properties(light PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_light_test;GZ_IP=127.0.0.1")

add_executable(embed_test tests/embed_test.c)
target_include_directories(embed_test PRIVATE include)
target_link_libraries(embed_test ${CMAKE_DL_LIBS} pthread)
add_test(NAME embed COMMAND embed_test $<TARGET_FILE:robosim_core> ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_SOURCE_DIR}/tests/cube.obj)
set_tests_properties(embed PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_embed_test;GZ_IP=127.0.0.1")

add_executable(camera_test tests/camera_test.cpp)
target_link_libraries(camera_test robosim_core gz-sim8::core)
add_test(NAME camera COMMAND camera_test ${CMAKE_SOURCE_DIR}/tests/cameras.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(camera PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_camera_test;GZ_IP=127.0.0.1")

add_executable(lidar_test tests/lidar_test.cpp)
target_link_libraries(lidar_test robosim_core gz-sim8::core)
add_test(NAME lidar COMMAND lidar_test ${CMAKE_SOURCE_DIR}/tests/lidar.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(lidar PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_lidar_test;GZ_IP=127.0.0.1")

add_executable(ground_test tests/ground_test.c)
target_link_libraries(ground_test robosim_core m)
add_test(NAME ground COMMAND ground_test ${CMAKE_SOURCE_DIR}/tests/ground.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(ground PROPERTIES TIMEOUT 40 WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/tests
  ENVIRONMENT "GZ_PARTITION=robosim_ground_test;GZ_IP=127.0.0.1")

add_executable(flight_test tests/flight_test.cpp)
add_test(NAME flight COMMAND flight_test)
