# AprilTag 管线：双后端检测 + IPPE 位姿 + 协方差 + POD 发布
add_library(photonvision_pipeline_apriltag STATIC
    apriltag_pipeline.cpp
    apriltag_pipeline.h
    tag_detector.cpp
    tag_detector.h
)
pv_target_common(photonvision_pipeline_apriltag)
target_include_directories(photonvision_pipeline_apriltag PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_pipeline_apriltag PUBLIC
    photonvision_pipeline
    photonvision_wire
    opencv_core
    opencv_imgproc
    opencv_calib3d
    opencv_aruco
    opencv_objdetect
    apriltag::apriltag
)
