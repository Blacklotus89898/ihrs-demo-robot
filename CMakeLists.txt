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
find_package(InHouseROS 0.7 REQUIRED)

foreach(program sim controller planner mux teleop mapper)
  add_executable(${program} src/${program}.cpp)
  target_link_libraries(${program} PRIVATE ihrs::bridge)
endforeach()
target_link_libraries(mapper PRIVATE ihrs::algo)

find_package(SDL2 QUIET)
if(SDL2_FOUND)
  add_executable(viewer src/viewer.cpp)
  target_link_libraries(viewer PRIVATE ihrs::bridge SDL2::SDL2)
else()
  message(STATUS "SDL2 not found: building without the viewer")
endif()

enable_testing()
add_executable(test_robot tests/test_robot.cpp)
target_link_libraries(test_robot PRIVATE ihrs::algo)
add_test(NAME robot COMMAND test_robot)
add_test(NAME drive COMMAND ${PROJECT_SOURCE_DIR}/tests/drive.sh $<TARGET_FILE_DIR:sim>)
add_test(NAME teleop COMMAND ${PROJECT_SOURCE_DIR}/tests/teleop.sh $<TARGET_FILE_DIR:sim>)
