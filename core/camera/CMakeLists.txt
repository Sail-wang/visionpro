# 相机层：ICamera 接口与纯逻辑（状态 / 设置 / 时钟 / 状态机），驱动实现在 camera/<vendor>/
add_library(photonvision_camera STATIC
    icamera.cpp
    icamera.h
    camera_clock.cpp
    camera_clock.h
    camera_manager.cpp
    camera_manager.h
    camera_loader.h
)
pv_target_common(photonvision_camera)
target_include_directories(photonvision_camera PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_camera PUBLIC photonvision_core_common photonvision_discovery photonvision_pipeline)

if(PV_WITH_HIK)
    # 驱动装载层依赖 camera(接口/时钟) 与 hik(实现)，单独成库以避免循环链接
    add_library(photonvision_camera_loader STATIC camera_loader_hik.cpp)
    pv_target_common(photonvision_camera_loader)
    target_include_directories(photonvision_camera_loader PUBLIC "${CMAKE_SOURCE_DIR}")
    target_link_libraries(photonvision_camera_loader PUBLIC photonvision_camera photonvision_hik)
    # MVS 头是 photonvision_hik 的 PRIVATE 依赖；loader 直接包含 hik_camera.hpp，需要同一 include 路径
    target_include_directories(photonvision_camera_loader SYSTEM PRIVATE "${MVS_SDK_ROOT}/Includes")
else()
    add_library(photonvision_camera_loader STATIC camera_loader_stub.cpp)
    pv_target_common(photonvision_camera_loader)
    target_include_directories(photonvision_camera_loader PUBLIC "${CMAKE_SOURCE_DIR}")
    target_link_libraries(photonvision_camera_loader PUBLIC photonvision_camera)
endif()
