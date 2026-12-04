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
