cmake_minimum_required(VERSION 3.16)
project(rigid LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)

# Fetched before add_compile_options so our warning flags don't apply to gtest.
include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.18.0
)
FetchContent_MakeAvailable(googletest)

add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)

add_library(rigid STATIC src/rigid.cpp src/so3.cpp src/se3.cpp src/skew.cpp)
target_include_directories(rigid PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rigid PUBLIC Eigen3::Eigen)

enable_testing()
include(GoogleTest)

add_executable(test_rigid tests/test_rigid.cpp tests/test_so3.cpp tests/test_se3.cpp tests/test_skew.cpp)
target_link_libraries(test_rigid PRIVATE rigid GTest::gtest_main)
gtest_discover_tests(test_rigid)

add_executable(spin_demo examples/spin_demo.cpp)
target_link_libraries(spin_demo PRIVATE rigid)

add_executable(expm_diag examples/expm_diag.cpp)
target_link_libraries(expm_diag PRIVATE rigid)

option(RIGID_BUILD_VIZ "Build MuJoCo/GLFW visualisation demos" OFF)

if(RIGID_BUILD_VIZ)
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

  add_executable(adjoint_demo viz/adjoint_demo.cpp)
  target_link_libraries(adjoint_demo PRIVATE rigid mujoco::mujoco glfw)
  target_include_directories(adjoint_demo PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../common/viewer")
  target_compile_definitions(adjoint_demo PRIVATE
    ADJOINT_XML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/viz/adjoint.xml")
  get_filename_component(MUJOCO_LIB_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
  set_target_properties(adjoint_demo PROPERTIES BUILD_RPATH "${MUJOCO_LIB_DIR}")
endif()
