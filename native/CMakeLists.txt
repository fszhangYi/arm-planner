cmake_minimum_required(VERSION 3.18)
project(arm_planner_native LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(arm_planner_native
  src/module.cpp
  src/robot.cpp
  src/collision.cpp
  src/bi_rrt.cpp
)
target_include_directories(arm_planner_native PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Place .pyd next to package for development installs
set_target_properties(arm_planner_native PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../src/arm_planner"
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../src/arm_planner"
)
