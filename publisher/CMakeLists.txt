project(photonvision_publisher LANGUAGES CXX)

# --- 海康 SDK（仅此包需要）---
set(MVS_SDK_ROOT "C:/Program Files (x86)/MVS/Development")
set(MVS_INCLUDE_DIR "${MVS_SDK_ROOT}/Includes")
set(MVS_LIB_DIR "${MVS_SDK_ROOT}/Libraries/win64")
find_library(MVS_LIB NAMES MvCameraControl PATHS "${MVS_LIB_DIR}" REQUIRED NO_DEFAULT_PATH)

# 分层：camera/ 相机采集（pImpl + RAII）  protocol/ 帧协议与环形队列
set(CAMERA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/camera")
set(PROTOCOL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/protocol")

add_executable(photonvision_publisher
    main.cpp
    "${CAMERA_DIR}/hikcamare.cpp"
    "${PROTOCOL_DIR}/frame_ring.cpp"
    "${CAMERA_DIR}/hikcamare.hpp"
    "${PROTOCOL_DIR}/protocol.h"
    "${PROTOCOL_DIR}/frame_sink.h"
    "${PROTOCOL_DIR}/frame_ring.h"
)

target_include_directories(photonvision_publisher PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CAMERA_DIR}"
    "${PROTOCOL_DIR}"
    "${MVS_INCLUDE_DIR}"
)

target_compile_options(photonvision_publisher PRIVATE /utf-8)

# 采集链路只依赖 MVS SDK 与标准库：帧通过进程内环形队列交付，没有通信层
target_link_libraries(photonvision_publisher PRIVATE
    "${MVS_LIB}"
)

# 项目级 DLL + 部署到 execute/
copy_project_dlls(photonvision_publisher)
deploy_to_execute(photonvision_publisher)