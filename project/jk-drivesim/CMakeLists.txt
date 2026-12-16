cmake_minimum_required(VERSION 3.16)
project(JKDriveSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

add_executable(jk_drivesim src/main.cpp)

target_link_libraries(jk_drivesim PRIVATE ${OpenCV_LIBS})

target_include_directories(jk_drivesim PRIVATE ${OpenCV_INCLUDE_DIRS})
