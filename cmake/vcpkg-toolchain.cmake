# CMAKE_TOOLCHAIN_FILE 入口：先按环境变量 VCPKG_ROOT 定位 vcpkg，
# 未设置时回退到本机常见安装位置，避免预设因环境变量缺失而指向
# /scripts/buildsystems/vcpkg.cmake 这种不存在的路径。
set(_pv_vcpkg_root "$ENV{VCPKG_ROOT}")
if(NOT _pv_vcpkg_root)
    foreach(_pv_candidate
            "D:/3rd-lib/vcpkg"
            "C:/vcpkg"
            "C:/dev/vcpkg"
            "${CMAKE_CURRENT_LIST_DIR}/../vcpkg")
        if(EXISTS "${_pv_candidate}/scripts/buildsystems/vcpkg.cmake")
            set(_pv_vcpkg_root "${_pv_candidate}")
            break()
        endif()
    endforeach()
endif()

if(NOT EXISTS "${_pv_vcpkg_root}/scripts/buildsystems/vcpkg.cmake")
    message(FATAL_ERROR
        "找不到 vcpkg：请设置环境变量 VCPKG_ROOT 指向 vcpkg 根目录"
        "（当前解析结果: '${_pv_vcpkg_root}'）。")
endif()

message(STATUS "使用 vcpkg: ${_pv_vcpkg_root}")
include("${_pv_vcpkg_root}/scripts/buildsystems/vcpkg.cmake")
