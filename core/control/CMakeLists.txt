# 控制面：命令队列（纯逻辑）
add_library(photonvision_control STATIC
    control_thread.cpp
    control_thread.h
)
pv_target_common(photonvision_control)
target_include_directories(photonvision_control PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_control PUBLIC photonvision_core_common nlohmann_json::nlohmann_json photonvision_platform)
