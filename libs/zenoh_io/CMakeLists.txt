# Zenoh 封装（pimpl）：上层不包含 zenoh 头。PRIVATE 链接 zenohcxx。
add_library(photonvision_zenoh_io STATIC
    zenoh_io.cpp
    zenoh_io.h
)
pv_target_common(photonvision_zenoh_io)
target_include_directories(photonvision_zenoh_io PUBLIC "${CMAKE_SOURCE_DIR}")
target_include_directories(photonvision_zenoh_io SYSTEM PRIVATE "${PV_ZENOH_ROOT}/zenoh-cpp/include" "${PV_ZENOH_ROOT}/zenoh-c/include")
target_compile_definitions(photonvision_zenoh_io PRIVATE ZENOHCXX_ZENOHC=1)
target_link_libraries(photonvision_zenoh_io PUBLIC photonvision_core_common PRIVATE zenohcxx::zenohc)
