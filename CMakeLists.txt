cmake_minimum_required(VERSION 3.22)
project(robosim VERSION 0.5.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra)

find_package(gz-sim8 REQUIRED)
find_package(gz-common5 REQUIRED COMPONENTS graphics geospatial)
find_package(gz-transport13 REQUIRED COMPONENTS log)

add_library(robosim_core SHARED src/actors.cpp src/core.cpp src/crash.cpp src/gz_backend.cpp src/hands.cpp src/infrared.cpp src/infrared_camera.cpp src/motion_camera.cpp src/sonar.cpp src/battery.cpp src/launcher.cpp src/radios.cpp src/radio/ether.cpp src/radio/link.cpp src/radio/profiles.cpp src/motor_faults.cpp src/map.cpp src/routes.cpp src/strips.cpp src/warmth.cpp src/faults.cpp src/hearing.cpp src/insight.cpp src/sound.cpp src/camera.cpp src/change.cpp src/climate.cpp src/clouds.cpp src/control.cpp src/dataset.cpp src/drops.cpp src/optics.cpp src/dvl.cpp src/flow.cpp src/ground_kinds.cpp src/lidar.cpp src/markers.cpp src/mesh.cpp src/model_check.cpp src/particles.cpp src/parts.cpp src/talk.cpp src/radar.cpp
  src/ray_cameras.cpp src/ray_sensors.cpp src/rays.cpp src/settings.cpp src/terrain.cpp src/urdf.cpp src/video.cpp src/video_output.cpp src/video_server.cpp src/views.cpp src/walls.cpp src/wind.cpp)
target_include_directories(robosim_core PUBLIC include)
find_package(PNG REQUIRED)
# FFmpeg without its GPL parts, made by scripts/build_video.sh.
set(VIDEO ${CMAKE_SOURCE_DIR}/build/video CACHE PATH "Where build_video.sh has put its libraries")
if(NOT EXISTS ${VIDEO}/lib/libavformat.so)
  message(FATAL_ERROR "Run scripts/build_video.sh first")
endif()
target_include_directories(robosim_core PRIVATE ${VIDEO}/include)
add_link_options(LINKER:-rpath-link,${VIDEO}/lib)
target_link_directories(robosim_core PRIVATE ${VIDEO}/lib)
target_link_libraries(robosim_core PRIVATE avformat avcodec swscale avutil)
target_link_libraries(robosim_core PRIVATE PNG::PNG gz-sim8::core gz-common5::graphics gz-common5::geospatial gz-transport13::log tinyxml2 ${CMAKE_DL_LIBS})
# Only the C interface is exported.
target_link_options(robosim_core PRIVATE
  "LINKER:--version-script=${CMAKE_SOURCE_DIR}/src/exports.map")
set_target_properties(robosim_core PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

# Systems for models, loaded by the name in their SDF. The folder looks like an installed Gazebo,
# because Gazebo searches that first: so ours come before its own.
set(PLUGIN_DIR ${CMAKE_BINARY_DIR}/gazebo/lib/${CMAKE_LIBRARY_ARCHITECTURE}/gz-sim-8/plugins)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
add_library(robosim-aircraft SHARED src/flight/aircraft.cpp)
target_link_libraries(robosim-aircraft PRIVATE gz-sim8::core gz-plugin2::register)
set_target_properties(robosim-aircraft PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${PLUGIN_DIR})
# These take the place of Gazebo's systems with the same names.
find_package(gz-sensors8 REQUIRED COMPONENTS imu magnetometer)
foreach(system advanced_lift_drag air_pressure air_speed dvl imu lift_drag magnetometer multicopter_motor_model navsat sensors)
  string(REPLACE _ - name ${system})
  add_library(gz-sim-${name}-system SHARED src/systems/${system}.cpp)
  target_link_libraries(gz-sim-${name}-system PRIVATE gz-sim8::core gz-plugin2::register gz-sensors8::core)
  if(system STREQUAL imu OR system STREQUAL magnetometer)
    target_link_libraries(gz-sim-${name}-system PRIVATE gz-sensors8::${system})
  endif()
  set_target_properties(gz-sim-${name}-system PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${PLUGIN_DIR})
endforeach()

# Of the newer Gazebo Jetty; third_party/gz-sim-jetty/README.md.
find_package(gz-common5 REQUIRED COMPONENTS graphics)
foreach(system DriveToPoseController:drive-to-pose-controller LookupWheelSlip:lookup-wheel-slip Hydrodynamics:hydrodynamics JointController:joint-controller WheelSlip:wheel-slip)
  string(REPLACE ":" ";" system ${system})
  list(GET system 0 file)
  list(GET system 1 name)
  add_library(gz-sim-${name}-system SHARED third_party/gz-sim-jetty/${file}.cc)
  target_link_libraries(gz-sim-${name}-system PRIVATE gz-sim8::core gz-plugin2::register gz-common5::graphics)
  set_target_properties(gz-sim-${name}-system PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${PLUGIN_DIR})
endforeach()

# Physics on MuJoCo beside Gazebo's own engines; third_party/gz-physics-mujoco/README.md.
set(MUJOCO ${CMAKE_SOURCE_DIR}/build/mujoco CACHE PATH "Where get_mujoco.sh has put it")
if(NOT EXISTS ${MUJOCO}/lib/libmujoco.so)
  message(FATAL_ERROR "Run scripts/get_mujoco.sh first")
endif()
find_package(gz-physics7 REQUIRED COMPONENTS sdf mesh heightmap)
file(GLOB MUJOCO_PLUGIN CONFIGURE_DEPENDS third_party/gz-physics-mujoco/*.cc)
add_library(gz-physics-mujoco-plugin SHARED ${MUJOCO_PLUGIN})
target_include_directories(gz-physics-mujoco-plugin PRIVATE third_party/gz-physics-mujoco ${MUJOCO}/include)
target_link_libraries(gz-physics-mujoco-plugin PRIVATE gz-physics7::sdf gz-physics7::mesh gz-physics7::heightmap gz-common5::geospatial ${MUJOCO}/lib/libmujoco.so)
set_target_properties(gz-physics-mujoco-plugin PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/gazebo/lib/${CMAKE_LIBRARY_ARCHITECTURE}/gz-physics-7/engine-plugins)

# Physics on Jolt: our own code, src/jolt/.
set(JOLT ${CMAKE_SOURCE_DIR}/build/jolt/src CACHE PATH "Where get_jolt.sh has put it")
if(NOT EXISTS ${JOLT}/Build/CMakeLists.txt)
  message(FATAL_ERROR "Run scripts/get_jolt.sh first")
endif()
set(DOUBLE_PRECISION ON CACHE BOOL "" FORCE)  # a world is kilometres wide
set(CPP_RTTI_ENABLED ON CACHE BOOL "" FORCE)
foreach(OPTION USE_AVX USE_AVX2 USE_FMADD USE_F16C USE_LZCNT USE_TZCNT  # any computer; and Eigen's types must stay as Gazebo's
    ENABLE_ALL_WARNINGS GENERATE_DEBUG_SYMBOLS INTERPROCEDURAL_OPTIMIZATION FLOATING_POINT_EXCEPTIONS_ENABLED ENABLE_OBJECT_STREAM ENABLE_INSTALL
    DEBUG_RENDERER_IN_DEBUG_AND_RELEASE PROFILER_IN_DEBUG_AND_RELEASE JPH_USE_VK JPH_USE_CPU_COMPUTE)
  set(${OPTION} OFF CACHE BOOL "" FORCE)
endforeach()
add_subdirectory(${JOLT}/Build ${CMAKE_BINARY_DIR}/jolt/build EXCLUDE_FROM_ALL)
set_target_properties(Jolt PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_VISIBILITY_PRESET hidden)
add_library(gz-physics-jolt-plugin SHARED src/jolt/world.cpp src/jolt/joints.cpp src/jolt/shapes.cpp src/jolt/plugin.cpp third_party/gz-physics-mujoco/MeshPieces.cc)
target_include_directories(gz-physics-jolt-plugin PRIVATE third_party/gz-physics-mujoco)
target_link_libraries(gz-physics-jolt-plugin PRIVATE Jolt gz-physics7::sdf gz-physics7::mesh gz-physics7::heightmap gz-common5::geospatial -Wl,--exclude-libs,ALL)
set_target_properties(gz-physics-jolt-plugin PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/gazebo/lib/${CMAKE_LIBRARY_ARCHITECTURE}/gz-physics-7/engine-plugins)

add_executable(robosim-headless apps/headless.c)
target_link_libraries(robosim-headless robosim_core m)

enable_testing()
add_executable(core_test tests/core_test.c)
target_link_libraries(core_test robosim_core m)
add_test(NAME core COMMAND core_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(core PROPERTIES RUN_SERIAL TRUE TIMEOUT 40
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
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_SOURCE_DIR}/tests/cube.obj ${CMAKE_SOURCE_DIR}/tests/drops.sdf)
set_tests_properties(embed PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_embed_test;GZ_IP=127.0.0.1")

# In the package this stands in front of ODE; the build itself uses ODE as it is.
find_path(ODE_INCLUDE ode/ode.h REQUIRED)
add_library(robosim_still SHARED src/still.cpp)
target_include_directories(robosim_still PRIVATE ${ODE_INCLUDE})
target_compile_options(robosim_still PRIVATE -O3 -fvisibility=hidden)
target_link_libraries(robosim_still PRIVATE ${CMAKE_DL_LIBS})
add_executable(still_test tests/still_test.cpp src/still.cpp)
target_link_libraries(still_test ode ${CMAKE_DL_LIBS})
add_test(NAME still COMMAND still_test)
set_tests_properties(still PROPERTIES TIMEOUT 60)

add_executable(parallel_test tests/parallel_test.cpp)
target_include_directories(parallel_test PRIVATE src)
target_link_libraries(parallel_test pthread)
add_test(NAME parallel COMMAND parallel_test)
set_tests_properties(parallel PROPERTIES TIMEOUT 30)

add_executable(video_test tests/video_test.cpp)
target_include_directories(video_test PRIVATE ${VIDEO}/include)
target_link_directories(video_test PRIVATE ${VIDEO}/lib)
target_link_libraries(video_test robosim_core avformat avcodec swscale avutil pthread)
add_test(NAME video COMMAND video_test ${CMAKE_SOURCE_DIR}/tests/video.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/video_out)
set_tests_properties(video PROPERTIES TIMEOUT 90
  ENVIRONMENT "GZ_PARTITION=robosim_video_test;GZ_IP=127.0.0.1")

add_executable(infrared_test tests/infrared_test.cpp src/infrared.cpp)
target_link_libraries(infrared_test robosim_core gz-sim8::core)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/infrared)
add_test(NAME infrared COMMAND infrared_test ${CMAKE_SOURCE_DIR}/tests/infrared.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/infrared)
set_tests_properties(infrared PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_infrared_test;GZ_IP=127.0.0.1")
add_executable(crash_test tests/crash_test.cpp)
target_link_libraries(crash_test robosim_core)
target_link_options(crash_test PRIVATE -rdynamic)
add_test(NAME crash COMMAND crash_test ${CMAKE_BINARY_DIR}/crash_test.log)

configure_file(tests/cube.obj ${CMAKE_BINARY_DIR}/late_cube.obj COPYONLY)
add_executable(bare_mesh_test tests/bare_mesh_test.c)
target_link_libraries(bare_mesh_test robosim_core m)
add_test(NAME bare_mesh COMMAND bare_mesh_test ${CMAKE_SOURCE_DIR}/tests/bare_mesh.sdf ${CMAKE_SOURCE_DIR}/config/server.config
  ${CMAKE_BINARY_DIR}/late_cube.obj)
set_tests_properties(bare_mesh PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_bare_mesh_test;GZ_IP=127.0.0.1")
add_executable(map_test tests/map_test.cpp)
target_link_libraries(map_test robosim_core)
add_test(NAME map COMMAND map_test ${CMAKE_SOURCE_DIR}/tests/map.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/map_test_out)
set_tests_properties(map PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_map_test;GZ_IP=127.0.0.1")
add_executable(jetty_test tests/jetty_test.cpp)
target_link_libraries(jetty_test robosim_core gz-sim8::core)
add_test(NAME jetty COMMAND jetty_test ${CMAKE_SOURCE_DIR}/tests/jetty.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(jetty PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_jetty_test;GZ_IP=127.0.0.1")
add_executable(extra_test tests/extra_test.cpp)
target_link_libraries(extra_test robosim_core gz-sim8::core)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/extra)
add_test(NAME extra COMMAND extra_test ${CMAKE_SOURCE_DIR}/tests/extra.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/extra)
set_tests_properties(extra PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_extra_test;GZ_IP=127.0.0.1")
add_executable(sound_test tests/sound_test.cpp src/sound.cpp)
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/sound)
add_test(NAME sound COMMAND sound_test ${CMAKE_BINARY_DIR}/sound)
add_executable(hearing_test tests/hearing_test.cpp)
target_include_directories(hearing_test PRIVATE ${VIDEO}/include)
target_link_directories(hearing_test PRIVATE ${VIDEO}/lib)
target_link_libraries(hearing_test robosim_core gz-sim8::core avformat avcodec avutil)
add_test(NAME hearing COMMAND hearing_test ${CMAKE_SOURCE_DIR}/tests/hearing.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/sound)
set_tests_properties(hearing PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_hearing_test;GZ_IP=127.0.0.1")
add_executable(routes_test tests/routes_test.cpp)
target_link_libraries(routes_test robosim_core pthread)
add_test(NAME routes COMMAND routes_test ${CMAKE_SOURCE_DIR}/tests/routes.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR})
set_tests_properties(routes PROPERTIES TIMEOUT 90
  ENVIRONMENT "GZ_PARTITION=robosim_routes_test;GZ_IP=127.0.0.1;GZ_SIM_RESOURCE_PATH=${CMAKE_SOURCE_DIR}/assets/models")
# The same way for the car of the library.
file(READ ${CMAKE_SOURCE_DIR}/tests/routes.sdf routes)
string(REPLACE robosim_van robosim_car routes "${routes}")
file(WRITE ${CMAKE_BINARY_DIR}/routes_car.sdf "${routes}")
add_test(NAME routes_car COMMAND routes_test ${CMAKE_BINARY_DIR}/routes_car.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR} robosim_car)
set_tests_properties(routes_car PROPERTIES TIMEOUT 90
  ENVIRONMENT "GZ_PARTITION=robosim_routes_car_test;GZ_IP=127.0.0.1;GZ_SIM_RESOURCE_PATH=${CMAKE_SOURCE_DIR}/assets/models")
# Compares worlds in robosim and in Gazebo as installed: scripts/parity.py.
add_executable(parity tests/parity.cpp)
target_link_libraries(parity robosim_core gz-sim8::core)
target_compile_definitions(parity PRIVATE ROBOSIM_SERVER_CONFIG="${CMAKE_SOURCE_DIR}/config/server.config")
add_executable(launch_test tests/launch_test.cpp)
target_link_libraries(launch_test robosim_core gz-sim8::core)
add_test(NAME launch COMMAND launch_test ${CMAKE_SOURCE_DIR}/tests/launch.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(launch PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_launch_test;GZ_IP=127.0.0.1")

add_executable(radio_test tests/radio_test.cpp)
target_link_libraries(radio_test robosim_core gz-sim8::core)
add_test(NAME radio COMMAND radio_test ${CMAKE_SOURCE_DIR}/tests/radio.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/radio_saved.sdf)
set_tests_properties(radio PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_radio_test;GZ_IP=127.0.0.1")
find_package(GTest QUIET)
if(GTest_FOUND)
  add_executable(radio_link_test tests/radio_link_test.cpp src/radio/ether.cpp src/radio/link.cpp src/radio/profiles.cpp)
  target_link_libraries(radio_link_test GTest::gtest_main)
  add_test(NAME radio_link COMMAND radio_link_test)
endif()
add_executable(faults_test tests/faults_test.cpp src/battery.cpp src/faults.cpp)
target_link_libraries(faults_test robosim_core gz-sim8::core)
add_test(NAME faults COMMAND faults_test ${CMAKE_SOURCE_DIR}/tests/faults.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(faults PROPERTIES TIMEOUT 90 ENVIRONMENT "GZ_PARTITION=robosim_faults_test;GZ_IP=127.0.0.1")
add_executable(optics_test tests/optics_test.cpp)
target_link_libraries(optics_test robosim_core gz-sim8::core)
add_test(NAME optics COMMAND optics_test ${CMAKE_SOURCE_DIR}/tests/optics.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/optics)
set_tests_properties(optics PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_optics_test;GZ_IP=127.0.0.1")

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

add_executable(season_test tests/season_test.cpp)
target_link_libraries(season_test robosim_core gz-sim8::core)
add_test(NAME season COMMAND season_test ${CMAKE_SOURCE_DIR}/tests/season/season.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_SOURCE_DIR}/tests/season/leaf.png)
set_tests_properties(season PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_season_test;GZ_IP=127.0.0.1")

add_executable(ground_test tests/ground_test.c)
target_link_libraries(ground_test robosim_core m)
add_test(NAME ground COMMAND ground_test ${CMAKE_SOURCE_DIR}/tests/ground.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
add_test(NAME newer COMMAND ground_test ${CMAKE_SOURCE_DIR}/tests/newer.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(newer PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_newer_test;GZ_IP=127.0.0.1")
set_tests_properties(ground PROPERTIES TIMEOUT 40 WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/tests
  ENVIRONMENT "GZ_PARTITION=robosim_ground_test;GZ_IP=127.0.0.1")

add_executable(actor_test tests/actor_test.c)
target_link_libraries(actor_test robosim_core m)
add_test(NAME actor COMMAND actor_test ${CMAKE_SOURCE_DIR}/tests/actor.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(actor PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_actor_test;GZ_IP=127.0.0.1")

add_executable(hands_test tests/hands_test.c)
target_link_libraries(hands_test robosim_core m)
add_test(NAME hands COMMAND hands_test ${CMAKE_SOURCE_DIR}/tests/hands.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(hands PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_hands_test;GZ_IP=127.0.0.1")

add_executable(insight_test tests/insight_test.cpp)
target_link_libraries(insight_test robosim_core gz-transport13::core)
add_test(NAME insight COMMAND insight_test ${CMAKE_SOURCE_DIR}/tests/insight.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(insight PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_insight_test;GZ_IP=127.0.0.1")

add_executable(parts_test tests/parts_test.cpp)
target_link_libraries(parts_test robosim_core gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
add_test(NAME parts COMMAND parts_test ${CMAKE_SOURCE_DIR}/tests/insight.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(parts PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_parts_test;GZ_IP=127.0.0.1")
add_executable(settings_test tests/settings_test.cpp)
target_link_libraries(settings_test robosim_core)
add_test(NAME settings COMMAND settings_test ${CMAKE_SOURCE_DIR}/tests/insight.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(settings PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_settings_test;GZ_IP=127.0.0.1")

add_executable(urdf_test tests/urdf_test.c)
target_link_libraries(urdf_test robosim_core m)
add_test(NAME urdf COMMAND urdf_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_SOURCE_DIR}/tests/robot.urdf)
set_tests_properties(urdf PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_urdf_test;GZ_IP=127.0.0.1")

add_executable(marker_test tests/marker_test.cpp)
target_link_libraries(marker_test robosim_core gz-transport13::core)
add_test(NAME marker COMMAND marker_test ${CMAKE_SOURCE_DIR}/tests/drop.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(marker PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_marker_test;GZ_IP=127.0.0.1")

add_executable(smoke_test tests/smoke_test.cpp)
target_link_libraries(smoke_test robosim_core gz-transport13::core)
add_test(NAME smoke COMMAND smoke_test ${CMAKE_SOURCE_DIR}/tests/smoke.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(smoke PROPERTIES TIMEOUT 40 ENVIRONMENT "GZ_PARTITION=robosim_smoke_test;GZ_IP=127.0.0.1")

add_executable(drops_test tests/drops_test.cpp src/drops.cpp)
target_link_libraries(drops_test robosim_core gz-transport13::core)
add_test(NAME drops COMMAND drops_test ${CMAKE_SOURCE_DIR}/tests/drops.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(drops PROPERTIES TIMEOUT 90 ENVIRONMENT "GZ_PARTITION=robosim_drops_test;GZ_IP=127.0.0.1")

add_executable(flight_test tests/flight_test.cpp)
add_test(NAME flight COMMAND flight_test)
add_executable(airframe_test tests/airframe_test.cpp)
target_link_libraries(airframe_test gz-sim8::core)
add_executable(airframe_table tests/airframe_table.cpp)
target_link_libraries(airframe_table gz-sim8::core)
add_test(NAME airframe COMMAND airframe_test ${CMAKE_SOURCE_DIR}/vehicles/robosim_talon/model.sdf)
set_tests_properties(airframe PROPERTIES TIMEOUT 120)

add_executable(wide_test tests/wide_test.cpp)
target_link_libraries(wide_test robosim_core gz-transport13::core)
add_test(NAME wide COMMAND wide_test ${CMAKE_SOURCE_DIR}/tests/wide.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(wide PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_wide_test;GZ_IP=127.0.0.1")

add_test(NAME ground_kinds COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/ground_kinds_test.py $<TARGET_FILE:robosim_core> ${CMAKE_SOURCE_DIR} ${CMAKE_BINARY_DIR}/ground_kinds_test)
set_tests_properties(ground_kinds PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_ground_kinds_test;GZ_IP=127.0.0.1")
add_test(NAME dataset COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/dataset_test.py $<TARGET_FILE:robosim_core> ${CMAKE_SOURCE_DIR} ${CMAKE_BINARY_DIR}/dataset_test)
set_tests_properties(dataset PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_dataset_test;GZ_IP=127.0.0.1")
add_test(NAME api COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/api_test.py ${CMAKE_SOURCE_DIR}/api)
# What each recommended physics engine must get right: hollow meshes, friction, an IMU at rest.
add_test(NAME physics COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/physics_test.py ${CMAKE_BINARY_DIR}/physics_test dart mujoco jolt)
set_tests_properties(api PROPERTIES TIMEOUT 90)
add_test(NAME scenario COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/scenario_test.py ${CMAKE_SOURCE_DIR}/api)
add_test(NAME packs COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/packs_test.py)
add_test(NAME sky COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/sky_test.py)
add_test(NAME fields COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/fields_test.py)
add_test(NAME land COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/land_test.py)
add_test(NAME lean COMMAND python3 -B ${CMAKE_SOURCE_DIR}/tests/lean_test.py)
add_test(NAME python COMMAND robosim-headless ${CMAKE_SOURCE_DIR}/tests/python.sdf --config ${CMAKE_SOURCE_DIR}/config/server.config --speed 0 --duration 6 --track box)
set_tests_properties(python PROPERTIES TIMEOUT 60 PASS_REGULAR_EXPRESSION "6.000,0.0000,0.0000,1.5000"
  ENVIRONMENT "GZ_PARTITION=robosim_python_test;GZ_IP=127.0.0.1;GZ_SIM_SYSTEM_PLUGIN_PATH=${CMAKE_SOURCE_DIR}/tests/python")
add_executable(radar_test tests/radar_test.cpp)
target_link_libraries(radar_test robosim_core gz-transport13::core)
add_test(NAME radar COMMAND radar_test ${CMAKE_SOURCE_DIR}/tests/radar.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(radar PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_radar_test;GZ_IP=127.0.0.1")
add_executable(dvl_test tests/dvl_test.cpp)
target_link_libraries(dvl_test robosim_core gz-transport13::core)
add_test(NAME dvl COMMAND dvl_test ${CMAKE_SOURCE_DIR}/tests/dvl.sdf ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(dvl PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_dvl_test;GZ_IP=127.0.0.1")

add_executable(sensor_test tests/sensor_test.cpp)
target_link_libraries(sensor_test robosim_core gz-sim8::core)
add_test(NAME sensor COMMAND sensor_test ${CMAKE_SOURCE_DIR}/tests/sensors.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(sensor PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_sensor_test;GZ_IP=127.0.0.1")

add_executable(labels_test tests/labels_test.cpp)
target_link_libraries(labels_test robosim_core gz-sim8::core)
add_test(NAME labels COMMAND labels_test ${CMAKE_SOURCE_DIR}/tests/labels.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(labels PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_labels_test;GZ_IP=127.0.0.1")

add_executable(lens_test tests/lens_test.cpp)
target_link_libraries(lens_test robosim_core gz-sim8::core)
add_test(NAME lens COMMAND lens_test ${CMAKE_SOURCE_DIR}/tests/lens.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(lens PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_lens_test;GZ_IP=127.0.0.1")

add_executable(control_test tests/control_test.cpp)
target_link_libraries(control_test robosim_core gz-sim8::core)
add_test(NAME control COMMAND control_test ${CMAKE_SOURCE_DIR}/tests/control.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(control PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_control_test;GZ_IP=127.0.0.1")

add_executable(record_test tests/record_test.cpp)
target_link_libraries(record_test robosim_core)
add_test(NAME record COMMAND record_test ${CMAKE_SOURCE_DIR}/tests/ground.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/recording)
set_tests_properties(record PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_record_test;GZ_IP=127.0.0.1")

# The Talon in the simulator, by servos and motor alone. Needs Gazebo's Python bindings.
execute_process(COMMAND python3 -c "import numpy, gz.transport13, gz.msgs10.param_pb2" RESULT_VARIABLE NO_GZ_PYTHON OUTPUT_QUIET ERROR_QUIET)
if(NOT NO_GZ_PYTHON)
  add_test(NAME aerobatics COMMAND python3 ${CMAKE_SOURCE_DIR}/scripts/fly_aerobatics.py)
  set_tests_properties(aerobatics PROPERTIES TIMEOUT 150 ENVIRONMENT "GZ_PARTITION=robosim_aerobatics_test;GZ_IP=127.0.0.1")
endif()

add_executable(moments_test tests/moments_test.cpp)
target_link_libraries(moments_test robosim_core gz-sim8::gz-sim8)
add_test(NAME moments COMMAND moments_test ${CMAKE_SOURCE_DIR}/tests/moments.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR}/moments_recording)
set_tests_properties(moments PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_moments_test;GZ_IP=127.0.0.1")

add_executable(view_test tests/view_test.cpp)
target_link_libraries(view_test robosim_core gz-sim8::core)
add_test(NAME view COMMAND view_test ${CMAKE_SOURCE_DIR}/tests/lidar.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(view PROPERTIES TIMEOUT 60
  ENVIRONMENT "GZ_PARTITION=robosim_view_test;GZ_IP=127.0.0.1")

add_executable(vibration_test tests/vibration_test.cpp)
target_link_libraries(vibration_test robosim_core gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
add_test(NAME vibration COMMAND vibration_test ${CMAKE_SOURCE_DIR}/tests/vibration.sdf
  ${CMAKE_SOURCE_DIR}/config/server.config)
set_tests_properties(vibration PROPERTIES TIMEOUT 40
  ENVIRONMENT "GZ_PARTITION=robosim_vibration_test;GZ_IP=127.0.0.1")

add_executable(wind_test tests/wind_test.cpp src/wind.cpp)
target_link_libraries(wind_test robosim_core gz-sim8::core)
add_test(NAME wind COMMAND wind_test ${CMAKE_SOURCE_DIR}/tests/wind.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR})
set_tests_properties(wind PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_wind_test;GZ_IP=127.0.0.1")

add_executable(clouds_test tests/clouds_test.cpp src/clouds.cpp src/climate.cpp src/wind.cpp)
target_link_libraries(clouds_test robosim_core gz-sim8::core)
add_test(NAME clouds COMMAND clouds_test ${CMAKE_SOURCE_DIR}/tests/climate.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR})
set_tests_properties(clouds PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_clouds_test;GZ_IP=127.0.0.1")
add_executable(climate_test tests/climate_test.cpp src/climate.cpp src/clouds.cpp src/wind.cpp)
target_link_libraries(climate_test robosim_core gz-sim8::core)
add_test(NAME climate COMMAND climate_test ${CMAKE_SOURCE_DIR}/tests/climate.sdf ${CMAKE_SOURCE_DIR}/config/server.config ${CMAKE_BINARY_DIR})
set_tests_properties(climate PROPERTIES TIMEOUT 60 ENVIRONMENT "GZ_PARTITION=robosim_climate_test;GZ_IP=127.0.0.1")
