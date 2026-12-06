cmake_minimum_required(VERSION 3.16)
project(arm2r LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

add_library(arm2r STATIC src/arm2r.cpp)
target_include_directories(arm2r PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

enable_testing()

add_executable(test_arm2r tests/test_arm2r.cpp)
target_link_libraries(test_arm2r PRIVATE arm2r)
add_test(NAME test_arm2r COMMAND test_arm2r)

add_executable(sample_workspace examples/sample_workspace.cpp)
target_link_libraries(sample_workspace PRIVATE arm2r)

option(ARM2R_BUILD_VIZ "Build MuJoCo/GLFW visualisation demos" OFF)

if(ARM2R_BUILD_VIZ)
  set(MUJOCO_DIR "$ENV{HOME}/tools/mujoco" CACHE PATH "Extracted MuJoCo release directory")

  find_library(MUJOCO_LIBRARY NAMES mujoco PATHS "${MUJOCO_DIR}/lib" NO_DEFAULT_PATH)
  find_path(MUJOCO_INCLUDE_DIR NAMES mujoco/mujoco.h PATHS "${MUJOCO_DIR}/include" NO_DEFAULT_PATH)
  if(NOT MUJOCO_LIBRARY OR NOT MUJOCO_INCLUDE_DIR)
    message(FATAL_ERROR "MuJoCo not found under MUJOCO_DIR=${MUJOCO_DIR}")
  endif()

  add_library(mujoco::mujoco SHARED IMPORTED)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")

  find_package(glfw3 3.3 REQUIRED)

  set(ARM2R_VIEWER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../common/viewer")

  add_executable(torus_demo viz/torus_demo.cpp)
  target_link_libraries(torus_demo PRIVATE arm2r mujoco::mujoco glfw)
  target_include_directories(torus_demo PRIVATE "${ARM2R_VIEWER_DIR}")
  target_compile_definitions(torus_demo PRIVATE
    TORUS_XML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/viz/torus.xml")
  get_filename_component(MUJOCO_LIB_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
  set_target_properties(torus_demo PROPERTIES BUILD_RPATH "${MUJOCO_LIB_DIR}")
endif()
