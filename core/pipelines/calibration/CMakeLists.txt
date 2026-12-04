# Calibration 管线：ChArUco 内参标定（OpenCV 后端），结果 JSON 发布 + Preview 叠加层
add_library(photonvision_pipeline_calibration STATIC
    calibration_pipeline.cpp
    calibration_pipeline.h
)
pv_target_common(photonvision_pipeline_calibration)
target_include_directories(photonvision_pipeline_calibration PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_pipeline_calibration PUBLIC
    photonvision_pipeline
    photonvision_wire
    opencv_core
    opencv_imgproc
    opencv_calib3d
    opencv_aruco
    opencv_objdetect
)
