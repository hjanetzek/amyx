# Building the example against an installed libamyx:
#   cmake -B build && cmake --build build      (or: c++ -std=c++17 amyx_play.cpp $(pkg-config --cflags --libs amyx))
cmake_minimum_required(VERSION 3.16)
project(amyx_play CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(amyx REQUIRED)
add_executable(amyx_play amyx_play.cpp)
target_link_libraries(amyx_play PRIVATE amyx::amyx)
