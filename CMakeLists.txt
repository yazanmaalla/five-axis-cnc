cmake_minimum_required(VERSION  3.16)
project(five_axis_cnc  LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)	
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(nlohmann_json REQUIRED)


add_executable(main src/main.cpp)


target_link_libraries (main  PRIVATE nlohmann_json::nlohmann_json)
