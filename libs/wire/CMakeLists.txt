# 裸字节线格式（POD + JSON 镜像）。热路径只用 POD，JSON 仅控制面 / 前端。
add_library(photonvision_wire STATIC
    wire.cpp
    wire.h
)
pv_target_common(photonvision_wire)
target_include_directories(photonvision_wire PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(photonvision_wire PUBLIC nlohmann_json::nlohmann_json)
