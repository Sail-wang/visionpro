# 视觉核心：与进程无关的纯逻辑子库。包含路径一律用 "core/..." / "libs/..." 相对仓库根。
add_library(photonvision_core_common INTERFACE)
target_include_directories(photonvision_core_common INTERFACE "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_core_common INTERFACE photonvision_protocol)

add_library(photonvision_discovery STATIC
    device_registry.cpp
    device_registry.h
)
pv_target_common(photonvision_discovery)
target_include_directories(photonvision_discovery PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_discovery PUBLIC photonvision_core_common)
