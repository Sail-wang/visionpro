# 遥测：事件环 / 状态快照 / PTP 监控
add_library(photonvision_telemetry STATIC
    telemetry.cpp
    telemetry.h
    ptp_monitor.cpp
)
pv_target_common(photonvision_telemetry)
target_include_directories(photonvision_telemetry PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_telemetry PUBLIC photonvision_camera nlohmann_json::nlohmann_json)
