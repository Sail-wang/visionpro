# 相机层：ICamera 接口与纯逻辑（状态 / 设置 / 时钟 / 状态机），驱动实现在 camera/<vendor>/
add_library(photonvision_camera STATIC
    icamera.cpp
    icamera.h
    camera_clock.cpp
    camera_clock.h
    camera_manager.cpp
    camera_manager.h
)
pv_target_common(photonvision_camera)
target_include_directories(photonvision_camera PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_camera PUBLIC photonvision_core_common photonvision_discovery)
