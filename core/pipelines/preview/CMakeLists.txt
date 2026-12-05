# Preview 管线：缩放 + MJPEG(默认)/H.264 编码，懒加载
add_library(photonvision_pipeline_preview STATIC
    preview_pipeline.cpp
    preview_pipeline.h
)
pv_target_common(photonvision_pipeline_preview)
target_include_directories(photonvision_pipeline_preview PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_pipeline_preview PUBLIC photonvision_pipeline photonvision_video photonvision_wire
    opencv_core
    opencv_imgcodecs
)
