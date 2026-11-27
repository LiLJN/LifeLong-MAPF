cmake_minimum_required(VERSION 3.14)
project(warehouse_mapf CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_executable(warehouse_mapf
  src/main.cpp
  src/pibt.cpp
  src/lacam.cpp
  src/cbs.cpp
  src/simulator.cpp
)
target_include_directories(warehouse_mapf PRIVATE include)
if(MSVC)
  target_compile_options(warehouse_mapf PRIVATE /W4)
else()
  target_compile_options(warehouse_mapf PRIVATE -Wall -Wextra)
endif()
