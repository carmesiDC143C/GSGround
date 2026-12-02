cmake_minimum_required(VERSION 3.20)
project(GSGround LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(GSG_BUILD_TESTS "Build the core tests" ON)
option(GSG_BUILD_PLUGIN "Build the 3ds Max plugin (Windows, needs the 3ds Max SDK)" ${WIN32})

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ------------------------------------------------------------------ core (no 3ds Max dependency)
add_library(gsground_core STATIC
  core/src/params.cpp
  core/src/ply_io.cpp
  core/src/grid.cpp
  core/src/classify.cpp
  core/src/surface.cpp
  core/src/meshing.cpp
  core/src/delaunay.cpp
  core/src/pipeline.cpp)
target_include_directories(gsground_core PUBLIC core/include)
find_package(Threads REQUIRED)
target_link_libraries(gsground_core PUBLIC Threads::Threads)
if(MSVC)
  target_compile_options(gsground_core PRIVATE /W3 $<$<NOT:$<CONFIG:Debug>>:/O2> /fp:precise /utf-8)
  target_compile_definitions(gsground_core PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
  # 3ds Max plugins use the dynamic release CRT
  set_property(TARGET gsground_core PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
else()
  target_compile_options(gsground_core PRIVATE -Wall -Wextra -O2)
endif()

# ------------------------------------------------------------------ tests
if(GSG_BUILD_TESTS)
  enable_testing()
  add_executable(gsg_tests tests/test_pipeline.cpp)
  target_link_libraries(gsg_tests PRIVATE gsground_core)
  if(MSVC)
    target_compile_definitions(gsg_tests PRIVATE _USE_MATH_DEFINES NOMINMAX)
    set_property(TARGET gsg_tests PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
  endif()
  add_test(NAME gsg_tests COMMAND gsg_tests ${CMAKE_BINARY_DIR}/gsg_test ${CMAKE_SOURCE_DIR}/presets)
endif()

# ------------------------------------------------------------------ command-line tool
add_executable(gsg_cli tools/gsg_cli.cpp)
target_link_libraries(gsg_cli PRIVATE gsground_core)
if(MSVC)
  set_property(TARGET gsg_cli PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
endif()

# ------------------------------------------------------------------ 3ds Max plugin
if(GSG_BUILD_PLUGIN)
  add_subdirectory(plugin)
endif()
