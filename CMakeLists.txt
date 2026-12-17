cmake_minimum_required(VERSION 3.20)
project(meshkit VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(MESHKIT_BUILD_TESTS "Build the GoogleTest suite" ON)
option(MESHKIT_BUILD_BENCH "Build the benchmarks" ON)
option(MESHKIT_SANITIZE "Build everything with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

if(MESHKIT_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(meshkit
  src/mesh.cpp
  src/generate.cpp
  src/io.cpp
  src/ray.cpp
  src/bvh.cpp
  src/topology.cpp)
target_include_directories(meshkit PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(NOT MSVC)
  target_compile_options(meshkit PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(meshinfo tools/meshinfo.cpp)
target_link_libraries(meshinfo PRIVATE meshkit)
add_executable(meshgen tools/meshgen.cpp)
target_link_libraries(meshgen PRIVATE meshkit)

if(MESHKIT_BUILD_BENCH)
  add_executable(bench_pick bench/bench_pick.cpp)
  target_link_libraries(bench_pick PRIVATE meshkit)
  add_executable(bench_load bench/bench_load.cpp bench/legacy_io.cpp)
  target_link_libraries(bench_load PRIVATE meshkit)
endif()

if(MESHKIT_BUILD_TESTS)
  enable_testing()
  find_package(GTest CONFIG QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.tar.gz
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
  endif()
  add_executable(meshkit_tests
    tests/test_measure.cpp
    tests/test_ray.cpp
    tests/test_bvh.cpp
    tests/test_topology.cpp
    tests/test_io.cpp)
  target_link_libraries(meshkit_tests PRIVATE meshkit GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(meshkit_tests)
endif()
