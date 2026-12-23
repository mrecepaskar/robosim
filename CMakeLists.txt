cmake_minimum_required(VERSION 3.22)
project(robosim VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra)

find_package(gz-sim8 REQUIRED)

add_library(robosim_core SHARED src/core.cpp src/gz_backend.cpp)
target_include_directories(robosim_core PUBLIC include)
target_link_libraries(robosim_core PRIVATE gz-sim8::core)
# Only the C interface is exported.
target_link_options(robosim_core PRIVATE
  "LINKER:--version-script=${CMAKE_SOURCE_DIR}/src/exports.map")
set_target_properties(robosim_core PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

add_executable(robosim-headless apps/headless.c)
target_link_libraries(robosim-headless robosim_core m)

enable_testing()
add_executable(core_test tests/core_test.c)
target_link_libraries(core_test robosim_core m)
add_test(NAME core COMMAND core_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(core PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_core_test;GZ_IP=127.0.0.1")
