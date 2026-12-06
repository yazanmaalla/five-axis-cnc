cmake_minimum_required(VERSION 3.16)
project(five_axis_cnc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(nlohmann_json REQUIRED)




add_executable(main src/main.cpp src/config.cpp
    src/kinematics.cpp)

target_include_directories(main PRIVATE include)

target_link_libraries(main PRIVATE nlohmann_json::nlohmann_json)


