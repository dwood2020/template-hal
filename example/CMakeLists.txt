cmake_minimum_required(VERSION 3.20)
project(template_hal_clock_example LANGUAGES CXX)

add_subdirectory(../include include)

add_executable(clock src/clock.cpp)
target_link_libraries(clock PRIVATE templateHal::templateHal)
