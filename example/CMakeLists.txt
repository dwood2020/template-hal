cmake_minimum_required(VERSION 3.20)

project(templateHalExample
    LANGUAGES CXX
)

add_subdirectory(.. template-hal)

add_executable(clock src/clock.cpp)
target_link_libraries(clock PRIVATE templateHal::templateHal)
