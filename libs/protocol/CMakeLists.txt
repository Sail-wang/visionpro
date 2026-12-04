# 帧协议（进程内，无第三方依赖）
# 像素所有权凭证、帧元数据、帧去向接口；FrameHub 在 frame_hub.{h,cpp} 中实现。
add_library(photonvision_protocol STATIC
    frame_hub.cpp
    frame_hub.h
    frame_sink.h
    protocol.h
)
pv_target_common(photonvision_protocol)
target_include_directories(photonvision_protocol PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
