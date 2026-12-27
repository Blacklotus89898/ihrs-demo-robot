cmake_minimum_required(VERSION 3.21)
project(ihrs_demo_robot LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion)

list(APPEND CMAKE_PREFIX_PATH ${PROJECT_SOURCE_DIR}/.deps/install) # scripts/get_inhouseros.sh
find_package(InHouseROS 0.15 REQUIRED)

foreach(program sim controller planner mux teleop mapper path_planner arbiter
        elevation_mapper terrain_map rock_detector collector)
  add_executable(${program} src/${program}.cpp)
  target_link_libraries(${program} PRIVATE ihrs::bridge)
endforeach()
foreach(program mapper path_planner arbiter controller elevation_mapper terrain_map teleop
        rock_detector collector planner)
  target_link_libraries(${program} PRIVATE ihrs::algo)
endforeach()

add_executable(mission src/mission.cpp) # works through a mission file
target_link_libraries(mission PRIVATE ihrs::bridge ihrs::algo)
add_executable(rl_driver src/rl_driver.cpp) # the learned driver
target_link_libraries(rl_driver PRIVATE ihrs::bridge ihrs::algo)
target_compile_definitions(rl_driver PRIVATE DEMO_DIR="${PROJECT_SOURCE_DIR}")

find_package(SDL2 QUIET)
if(SDL2_FOUND)
  add_executable(viewer src/viewer.cpp)
  target_link_libraries(viewer PRIVATE ihrs::bridge SDL2::SDL2)
  add_executable(viewer3d src/viewer3d.cpp) # the hills from above; needs no MuJoCo
  target_link_libraries(viewer3d PRIVATE ihrs::bridge ihrs::algo SDL2::SDL2)
else()
  message(STATUS "SDL2 not found: building without the viewer")
endif()

# sim3d: the rover on hills, in MuJoCo (scripts/get_mujoco.sh). Optional.
option(IHRS_DEMO_MUJOCO "Build sim3d if MuJoCo is found" ON)
if(IHRS_DEMO_MUJOCO)
  list(APPEND CMAKE_PREFIX_PATH ${PROJECT_SOURCE_DIR}/.deps/mujoco-4.2.0)
  find_package(mujoco 4 QUIET)
endif()
if(IHRS_DEMO_MUJOCO AND mujoco_FOUND)
  message(STATUS "sim3d: on (MuJoCo ${mujoco_VERSION})")
  add_executable(sim3d src/sim3d.cpp)
  target_link_libraries(sim3d PRIVATE ihrs::bridge ihrs::algo mujoco::mujoco)
  add_executable(test_arm_sim tests/test_arm_sim.cpp) # the arm's physics, without messaging
  target_link_libraries(test_arm_sim PRIVATE ihrs::bridge ihrs::algo mujoco::mujoco)
  add_executable(test_rocks_sim tests/test_rocks_sim.cpp) # rocks from the simulated lidar
  target_link_libraries(test_rocks_sim PRIVATE ihrs::bridge ihrs::algo mujoco::mujoco)
  add_executable(test_collect_sim tests/test_collect_sim.cpp) # a pickup, without messaging
  target_link_libraries(test_collect_sim PRIVATE ihrs::bridge ihrs::algo mujoco::mujoco)
  add_executable(scenario src/scenario.cpp) # one unattended run of the 3D stack
  target_link_libraries(scenario PRIVATE ihrs::bridge ihrs::algo) # algo: mission.hpp checks the file
  target_compile_definitions(scenario PRIVATE DEMO_DIR="${PROJECT_SOURCE_DIR}")
  add_executable(test_world_sim tests/test_world_sim.cpp) # drawn worlds in MuJoCo
  target_link_libraries(test_world_sim PRIVATE ihrs::bridge ihrs::algo mujoco::mujoco)
  # MuJoCo's headers are not ours to warn about.
  get_target_property(mujoco_includes mujoco::mujoco INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(sim3d SYSTEM PRIVATE ${mujoco_includes})
  target_include_directories(test_arm_sim SYSTEM PRIVATE ${mujoco_includes})
  target_include_directories(test_rocks_sim SYSTEM PRIVATE ${mujoco_includes})
  target_include_directories(test_collect_sim SYSTEM PRIVATE ${mujoco_includes})
  target_include_directories(test_world_sim SYSTEM PRIVATE ${mujoco_includes})
  if(SDL2_FOUND) # the 3D window draws with OpenGL in an SDL window
    target_compile_definitions(sim3d PRIVATE SIM3D_VIEW)
    target_link_libraries(sim3d PRIVATE SDL2::SDL2)
  else()
    message(STATUS "sim3d: SDL2 not found, building without --view")
  endif()
else()
  message(STATUS "sim3d: off (MuJoCo not found or IHRS_DEMO_MUJOCO=OFF)")
endif()

enable_testing()
add_executable(test_robot tests/test_robot.cpp)
target_link_libraries(test_robot PRIVATE ihrs::algo)
add_test(NAME robot COMMAND test_robot)
add_executable(test_mission tests/test_mission.cpp)
target_link_libraries(test_mission PRIVATE ihrs::algo)
add_test(NAME mission_steps COMMAND test_mission)
add_executable(test_rl_parity tests/test_rl_parity.cpp) # the observation, Python against C++
target_link_libraries(test_rl_parity PRIVATE ihrs::algo)
add_test(NAME rl_parity
         COMMAND test_rl_parity ${PROJECT_SOURCE_DIR}/tests/data/rl_parity.txt
                 ${PROJECT_SOURCE_DIR})
add_test(NAME drive COMMAND ${PROJECT_SOURCE_DIR}/tests/drive.sh $<TARGET_FILE_DIR:sim>)
add_test(NAME teleop COMMAND ${PROJECT_SOURCE_DIR}/tests/teleop.sh $<TARGET_FILE_DIR:sim>)
add_test(NAME replay COMMAND ${PROJECT_SOURCE_DIR}/tests/replay.sh $<TARGET_FILE_DIR:sim>)
add_test(NAME launch COMMAND ${PROJECT_SOURCE_DIR}/tests/launch.sh $<TARGET_FILE_DIR:sim>)
add_test(NAME sweep COMMAND ${PROJECT_SOURCE_DIR}/tests/sweep.sh) # with a stand-in scenario
add_test(NAME proxmox_lxc COMMAND ${PROJECT_SOURCE_DIR}/tests/proxmox_lxc.sh) # stand-in ssh, pct
if(TARGET sim3d)
  add_test(NAME arm_sim COMMAND test_arm_sim)
  add_test(NAME rocks_sim COMMAND test_rocks_sim)
  add_test(NAME collect_sim COMMAND test_collect_sim)
  add_test(NAME world_sim COMMAND test_world_sim)
  add_test(NAME dump_model
           COMMAND ${PROJECT_SOURCE_DIR}/tests/dump_model.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME collector COMMAND ${PROJECT_SOURCE_DIR}/tests/collector.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME arm_teleop
           COMMAND ${PROJECT_SOURCE_DIR}/tests/arm_teleop.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME drive3d COMMAND ${PROJECT_SOURCE_DIR}/tests/drive3d.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME mission COMMAND ${PROJECT_SOURCE_DIR}/tests/mission.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME carry COMMAND ${PROJECT_SOURCE_DIR}/tests/carry.sh $<TARGET_FILE_DIR:sim3d>)
  add_test(NAME scenario COMMAND ${PROJECT_SOURCE_DIR}/tests/scenario.sh $<TARGET_FILE_DIR:sim3d>)
  set_tests_properties(scenario PROPERTIES RUN_SERIAL TRUE) # a whole stack, twice
  # It checks rates per real second, which other tests running alongside would lower.
  set_tests_properties(drive3d PROPERTIES RUN_SERIAL TRUE)
  foreach(map truth sensors)
    add_test(NAME drive3d_route_${map}
             COMMAND ${PROJECT_SOURCE_DIR}/tests/drive3d_route.sh $<TARGET_FILE_DIR:sim3d> ${map})
  endforeach()
  # Two whole pickups; with the truth only (tests/collect.sh says why).
  add_test(NAME collect_truth
           COMMAND ${PROJECT_SOURCE_DIR}/tests/collect.sh $<TARGET_FILE_DIR:sim3d> truth)
endif()
