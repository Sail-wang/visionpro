# photonvision-core：视觉核心进程
add_executable(photonvision_core
    config.cpp
    core_app.cpp
    main.cpp
)
pv_target_common(photonvision_core)
target_include_directories(photonvision_core PRIVATE "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_core PRIVATE
    photonvision_control
    photonvision_telemetry
    photonvision_camera
    photonvision_camera_loader
    photonvision_pipeline_preview
    photonvision_pipeline_apriltag
    photonvision_pipeline_calibration
    photonvision_discovery
    photonvision_protocol
    photonvision_platform
    photonvision_zenoh_io
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    spdlog::spdlog
)
copy_runtime_dlls(photonvision_core)
deploy_to_execute(photonvision_core)
