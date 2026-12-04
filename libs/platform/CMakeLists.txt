# 平台层：线程命名 / 计时精度 / 热插拔。业务代码不出现平台宏。
add_library(photonvision_platform STATIC
    platform.cpp
    platform.h
    device_watcher.cpp
    device_watcher.h
    device_watcher_win.cpp
    device_watcher_linux.cpp
)
pv_target_common(photonvision_platform)
target_include_directories(photonvision_platform PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
if(WIN32)
    target_link_libraries(photonvision_platform PUBLIC cfgmgr32 winmm)
endif()
option(PV_WITH_UDEV "Linux: 用 libudev 做热插拔监听" OFF)
if(NOT WIN32 AND PV_WITH_UDEV)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(UDEV REQUIRED IMPORTED_TARGET libudev)
    target_link_libraries(photonvision_platform PUBLIC PkgConfig::UDEV)
    target_compile_definitions(photonvision_platform PUBLIC PV_WITH_UDEV=1)
endif()
