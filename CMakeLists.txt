cmake_minimum_required(VERSION 3.20)
project(photonvision_suite LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ============================================================
# === 项目级共享依赖（所有子包共用）===
# ============================================================

# --- zenoh-c (C 库) ---
set(zenohc_ROOT "D:/3rd-lib/zenoh-c")
list(APPEND CMAKE_PREFIX_PATH "${zenohc_ROOT}")
find_package(zenohc REQUIRED)

# --- zenoh-cpp (C++ 封装) ---
set(zenohcxx_ROOT "D:/3rd-lib/zenoh-cpp")
list(APPEND CMAKE_PREFIX_PATH "${zenohcxx_ROOT}")
find_package(zenohcxx REQUIRED)

# --- fastcdr (序列化) ---
find_package(fastcdr CONFIG REQUIRED)

# ============================================================
# === 公共辅助函数 ===
# ============================================================

# 将项目级运行时 DLL（zenohc, fastcdr）复制到指定 target 的构建输出目录
function(copy_project_dlls target)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:zenohc::shared>
        $<TARGET_FILE_DIR:${target}>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:fastcdr>
        $<TARGET_FILE_DIR:${target}>
        COMMENT "Copying project DLLs (zenohc, fastcdr, yaml-cpp) to $<TARGET_FILE_DIR:${target}>"
    )
endfunction()

# 将 target 可执行文件及项目级 DLL 部署到 execute/ 目录
function(deploy_to_execute target)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/execute"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:${target}>
        "${CMAKE_SOURCE_DIR}/execute"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:zenohc::shared>
        "${CMAKE_SOURCE_DIR}/execute"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:fastcdr>
        "${CMAKE_SOURCE_DIR}/execute"
        COMMENT "Deploying ${target} to execute/"
    )
endfunction()

# ============================================================
# === 子项目 ===
# ============================================================
add_subdirectory(msg)
add_subdirectory(publisher)
add_subdirectory(viewer)
add_subdirectory(test)
