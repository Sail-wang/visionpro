# photonvision-server：服务后端（HTTP/WS API、配置存储、编排、预览转发）
find_package(httplib CONFIG REQUIRED)
add_library(photonvision_server_lib STATIC
    config_store.cpp config_store.h
    zenoh_bridge.cpp zenoh_bridge.h
    http_api.cpp http_api.h
    process_supervisor.cpp process_supervisor.h
)
pv_target_common(photonvision_server_lib)
target_include_directories(photonvision_server_lib PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_server_lib PUBLIC
    photonvision_wire
    photonvision_platform
    photonvision_zenoh_io
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    spdlog::spdlog
    httplib::httplib
)

add_executable(photonvision_server main.cpp)
pv_target_common(photonvision_server)
target_include_directories(photonvision_server PRIVATE "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_server PRIVATE photonvision_server_lib)
copy_runtime_dlls(photonvision_server)
deploy_to_execute(photonvision_server)
