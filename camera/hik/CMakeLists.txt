# 海康驱动：唯一引用 MVS SDK 的目标。PRIVATE 链接，头文件不导出 SDK 类型之外的依赖。
set(MVS_SDK_ROOT "C:/Program Files (x86)/MVS/Development" CACHE PATH "MVS SDK 根目录")
find_library(MVS_LIB NAMES MvCameraControl PATHS "${MVS_SDK_ROOT}/Libraries/win64" "${MVS_SDK_ROOT}/Libraries/aarch64" REQUIRED NO_DEFAULT_PATH)

add_library(photonvision_hik STATIC
    hik_camera.cpp
    hik_camera.hpp
)
pv_target_common(photonvision_hik)
target_include_directories(photonvision_hik PUBLIC "${CMAKE_SOURCE_DIR}" SYSTEM PRIVATE "${MVS_SDK_ROOT}/Includes")
target_link_libraries(photonvision_hik PUBLIC photonvision_camera photonvision_platform PRIVATE "${MVS_LIB}")
