# 命令行工具（不依赖硬件）
add_executable(synthetic_camera synthetic_camera.cpp)
pv_target_common(synthetic_camera)
target_link_libraries(synthetic_camera PRIVATE photonvision_protocol)
deploy_to_execute(synthetic_camera)

if(PV_WITH_HIK AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/hik_probe.cpp")
    add_executable(hik_probe hik_probe.cpp)
    pv_target_common(hik_probe)
    target_link_libraries(hik_probe PRIVATE photonvision_hik)
    target_include_directories(hik_probe SYSTEM PRIVATE "${MVS_SDK_ROOT}/Includes")
    deploy_to_execute(hik_probe)
endif()

if(PV_WITH_VIDEO AND PV_WITH_ZENOH AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/preview_probe.cpp")
    add_executable(preview_probe preview_probe.cpp)
    pv_target_common(preview_probe)
    target_link_libraries(preview_probe PRIVATE photonvision_zenoh_io photonvision_wire PkgConfig::FFMPEG)
    copy_runtime_dlls(preview_probe)
endif()

# zenoh 连通性探针（跨进程）：listen / connect 两种模式
if(PV_WITH_ZENOH AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/zenoh_pub_probe.cpp")
    add_executable(zenoh_pub_probe zenoh_pub_probe.cpp)
    pv_target_common(zenoh_pub_probe)
    target_link_libraries(zenoh_pub_probe PRIVATE photonvision_zenoh_io)
    copy_runtime_dlls(zenoh_pub_probe)
endif()

add_executable(tag_synth_pub tag_synth_pub.cpp)
pv_target_common(tag_synth_pub)
target_include_directories(tag_synth_pub PRIVATE "${CMAKE_SOURCE_DIR}")
target_link_libraries(tag_synth_pub PRIVATE photonvision_wire photonvision_platform photonvision_zenoh_io)
copy_runtime_dlls(tag_synth_pub)
