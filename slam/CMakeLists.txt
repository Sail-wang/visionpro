# photonvision-slam：SLAM 进程（订阅 tags/imu/odom → EKF 估计 → 位姿发布）
add_library(photonvision_slam_lib STATIC
    slam_app.cpp
    slam_app.h
    ekf_localizer.cpp
    ekf_localizer.h
    tag_map.cpp
    tag_map.h
    measurement.h
    bounded_queue.h
)
pv_target_common(photonvision_slam_lib)
target_include_directories(photonvision_slam_lib PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_slam_lib PUBLIC
    photonvision_wire
    photonvision_platform
    photonvision_zenoh_io
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    Eigen3::Eigen
)

add_executable(photonvision_slam main.cpp)
pv_target_common(photonvision_slam)
target_include_directories(photonvision_slam PRIVATE "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_slam PRIVATE photonvision_slam_lib spdlog::spdlog)
copy_runtime_dlls(photonvision_slam)
deploy_to_execute(photonvision_slam)
