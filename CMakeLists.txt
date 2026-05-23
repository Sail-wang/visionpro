cmake_minimum_required(VERSION 3.20)
project(photonvision_suite LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# === 共享依赖：zenoh-c（两个子项目都需要）===
set(zenohc_ROOT "D:/3rd-lib/zenoh-c")
list(APPEND CMAKE_PREFIX_PATH "${zenohc_ROOT}")
find_package(zenohc REQUIRED)

set(zenohcxx_ROOT "D:/3rd-lib/zenoh-cpp")
list(APPEND CMAKE_PREFIX_PATH "${zenohcxx_ROOT}")
find_package(zenohcxx REQUIRED)

find_package(fastcdr CONFIG REQUIRED)

add_subdirectory(msg)
add_subdirectory(publisher)
add_subdirectory(viewer)
add_subdirectory(test)
