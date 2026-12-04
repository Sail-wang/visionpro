# 视频编码：libavcodec 封装（qsv / mf / rkmpp / x264 按优先级回退）。PRIVATE 链接 ffmpeg。
add_library(photonvision_video STATIC
    video_encoder.cpp
    video_encoder.h
)
pv_target_common(photonvision_video)
target_include_directories(photonvision_video PUBLIC "${CMAKE_SOURCE_DIR}")
if(MSVC)
    target_compile_options(photonvision_video PRIVATE /fp:fast)
endif()
target_include_directories(photonvision_video SYSTEM PRIVATE ${FFMPEG_INCLUDE_DIRS})
target_link_directories(photonvision_video PRIVATE ${FFMPEG_LIBRARY_DIRS})
target_link_libraries(photonvision_video PUBLIC photonvision_core_common PkgConfig::FFMPEG)
