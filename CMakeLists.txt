cmake_minimum_required(VERSION 3.20)
if(POLICY CMP0141)
    cmake_policy(SET CMP0141 NEW) # 允许用 CMAKE_MSVC_DEBUG_INFORMATION_FORMAT 控制 /Zi /Z7
endif()
project(photonvision_suite LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ============================================================
# 构建开关：按需裁剪，便于无硬件 / 无第三方环境只编译纯逻辑模块
# ============================================================
option(PV_WITH_ZENOH    "Zenoh IPC (libs/zenoh_io, core/slam/server 进程)" ON)
option(PV_WITH_OPENCV   "OpenCV (管线、标定)"                                 ON)
option(PV_WITH_VIDEO    "ffmpeg/libavcodec 编码 (libs/video)"                  ON)
option(PV_WITH_HIK      "海康 MVS SDK (camera/hik)"                           ON)
option(PV_WITH_GTSAM    "GTSAM 因子图后端 (可选)"                              OFF)
option(PV_BUILD_TESTS   "单元 / 集成测试"                                      ON)
option(PV_BUILD_TOOLS   "命令行工具"                                            ON)
option(PV_DEPLOY        "构建后复制可执行文件到 execute/"                        ON)

set(PV_ZENOH_ROOT "" CACHE PATH "zenoh-c / zenoh-cpp 预编译安装根目录 (含 zenoh-c/ zenoh-cpp/ 两个子目录)")
# 在添加子目录前定义：core/camera(加载层) 先于 camera/hik 配置，两者都用到该路径
set(MVS_SDK_ROOT "C:/Program Files (x86)/MVS/Development" CACHE PATH "海康 MVS SDK 根目录")

if(MSVC)
    # /MP：单个工程内多源文件并行编译（工程间并行由 MSBuild /m 负责）
    add_compile_options(/W4 /permissive- /utf-8 /Zc:preprocessor /MP)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ============================================================
# 编译缓存：sccache / ccache 装了就用，没装自动跳过
# ============================================================
option(PV_USE_COMPILER_CACHE "用 sccache/ccache 缓存编译结果" ON)
if(PV_USE_COMPILER_CACHE)
    if(CMAKE_GENERATOR MATCHES "Visual Studio")
        # VS 生成器不实现 <LANG>_COMPILER_LAUNCHER（仅 Makefile/Ninja 支持），
        # 这里不启用缓存；增量速度靠 /m + /MP 和关闭 VCPKG_APPLOCAL_DEPS。
        message(STATUS "编译器缓存: Visual Studio 生成器不支持，跳过（Ninja/Makefile 生成器可启用）")
    else()
        find_program(PV_COMPILER_CACHE_PROGRAM NAMES sccache ccache
                     HINTS "D:/3rd-lib/sccache" "$ENV{LOCALAPPDATA}/sccache")
        if(PV_COMPILER_CACHE_PROGRAM)
            set(CMAKE_CXX_COMPILER_LAUNCHER "${PV_COMPILER_CACHE_PROGRAM}")
            set(CMAKE_C_COMPILER_LAUNCHER "${PV_COMPILER_CACHE_PROGRAM}")
            if(MSVC)
                # 嵌入式调试信息 (/Z7)：Debug/RelWithDebInfo 也能命中缓存
                set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<$<CONFIG:Debug,RelWithDebInfo>:Embedded>")
            endif()
            message(STATUS "编译器缓存: ${PV_COMPILER_CACHE_PROGRAM}")
        else()
            message(STATUS "编译器缓存: 未找到 sccache/ccache，跳过")
        endif()
    endif()
endif()

# ============================================================
# 第三方依赖（vcpkg 清单模式；zenoh 用预编译包）
# ============================================================
if(PV_WITH_OPENCV)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco imgcodecs)
    if(PV_WITH_OPENCV) # apriltag 随 OpenCV 一起由 vcpkg 提供
        find_package(apriltag CONFIG REQUIRED)
    endif()
endif()
if(PV_WITH_ZENOH)
    if(NOT PV_ZENOH_ROOT AND WIN32 AND EXISTS "D:/3rd-lib/zenoh-c")
        set(PV_ZENOH_ROOT "D:/3rd-lib")
    endif()
    list(APPEND CMAKE_PREFIX_PATH "${PV_ZENOH_ROOT}/zenoh-c" "${PV_ZENOH_ROOT}/zenoh-cpp")
    find_package(zenohc REQUIRED)
    find_package(zenohcxx REQUIRED)
endif()
if(PV_WITH_VIDEO)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavutil libswscale)
endif()
if(PV_WITH_GTSAM)
    find_package(GTSAM REQUIRED)
endif()
find_package(nlohmann_json REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

# ============================================================
# 公共辅助
# ============================================================
function(pv_target_common target)
    target_compile_features(${target} PRIVATE cxx_std_17)
    if(MSVC)
        target_compile_options(${target} PRIVATE /utf-8)
    endif()
endfunction()

# 把目标依赖的运行时 DLL 复制到其构建输出目录。
# vcpkg 的 VCPKG_APPLOCAL_DEPS 每次构建都会重新扫描依赖（约 17 s），已默认关闭；
# 这里用 $<TARGET_RUNTIME_DLLS> 按目标精确复制（copy_if_different，未变化时几乎零成本）。
function(copy_runtime_dlls target)
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.21)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:${target}> $<TARGET_FILE_DIR:${target}>
            COMMAND_EXPAND_LISTS)
    endif()
    if(PV_WITH_ZENOH AND TARGET zenohc::shared)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:zenohc::shared> $<TARGET_FILE_DIR:${target}>)
    endif()
endfunction()

# 部署到 execute/（与 DLL 同目录，直接可运行）
function(deploy_to_execute target)
    if(NOT PV_DEPLOY)
        return()
    endif()
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/execute"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:${target}> "${CMAKE_SOURCE_DIR}/execute"
        COMMENT "Deploying ${target} to execute/")
endfunction()

if(PV_BUILD_TESTS)
    enable_testing() # 必须在 add_subdirectory(tests) 之前
endif()

# ============================================================
# 子目录（按存在性加入，允许只检出部分模块）
# ============================================================
foreach(sub
        libs/protocol libs/wire libs/platform libs/zenoh_io libs/video
        core camera/hik slam server tools tests)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${sub}/CMakeLists.txt")
        add_subdirectory(${sub})
    endif()
endforeach()

