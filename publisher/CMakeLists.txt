project(photonvision_publisher LANGUAGES CXX)

# --- 海康 SDK（仅此包需要）---
set(MVS_SDK_ROOT "C:/Program Files (x86)/MVS/Development")
set(MVS_INCLUDE_DIR "${MVS_SDK_ROOT}/Includes")
set(MVS_LIB_DIR "${MVS_SDK_ROOT}/Libraries/win64")
find_library(MVS_LIB NAMES MvCameraControl PATHS "${MVS_LIB_DIR}" REQUIRED NO_DEFAULT_PATH)

find_package(yaml-cpp CONFIG REQUIRED)

add_executable(photonvision_publisher main.cpp hikcamare.cpp)

target_include_directories(photonvision_publisher PRIVATE
    "${MVS_INCLUDE_DIR}"
    "${CMAKE_SOURCE_DIR}"
)

target_compile_options(photonvision_publisher PRIVATE /utf-8)
target_compile_definitions(photonvision_publisher PRIVATE ZENOHC_DYN_LIB ZENOHCXX_ZENOHC)

target_link_libraries(photonvision_publisher PRIVATE
    zenohcxx::zenohc
    photonvision_msg
    yaml-cpp::yaml-cpp
    "${MVS_LIB}"
)

# 项目级 DLL + 部署到 execute/
copy_project_dlls(photonvision_publisher)

add_custom_command(TARGET photonvision_publisher POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    $<TARGET_FILE:yaml-cpp::yaml-cpp>
    $<TARGET_FILE_DIR:photonvision_publisher>
    COMMENT "Copying Yaml DLL to build dir"
)

deploy_to_execute(photonvision_publisher)
add_custom_command(TARGET photonvision_publisher POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    $<TARGET_FILE:yaml-cpp::yaml-cpp>
    "${CMAKE_SOURCE_DIR}/execute"
    COMMENT "Copying Yaml DLL to build dir"
)
