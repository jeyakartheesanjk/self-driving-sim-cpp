cmake_minimum_required(VERSION 3.16)
project(JKDriveSimV2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# V2: the script's `cmake --build build --config Release` is ignored by single-config generators (Makefiles, Ninja),
# which left the script's build without any optimization. Default to Release when no build type is given.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(OpenCV REQUIRED)

add_executable(jk_drivesim_v2 src/main.cpp)
target_link_libraries(jk_drivesim_v2 PRIVATE ${OpenCV_LIBS})
target_include_directories(jk_drivesim_v2 PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(jk_drivesim_v2 PRIVATE -Wall -Wextra)
