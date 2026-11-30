project(photonvision_viewer LANGUAGES CXX)

# --- OpenCV（仅此包需要）---
set(OpenCV_ROOT "D:/3rd-lib/opencv/build")
list(APPEND CMAKE_PREFIX_PATH "${OpenCV_ROOT}")
find_package(OpenCV REQUIRED)

add_executable(photonvision_viewer main.cpp)

target_include_directories(photonvision_viewer PRIVATE "${CMAKE_SOURCE_DIR}")

target_compile_options(photonvision_viewer PRIVATE /utf-8)
target_compile_definitions(photonvision_viewer PRIVATE ZENOHC_DYN_LIB ZENOHCXX_ZENOHC)

target_link_libraries(photonvision_viewer PRIVATE
    zenohcxx::zenohc
    ${OpenCV_LIBS}
    photonvision_msg
)

# 项目级 DLL（zenohc, fastcdr）
copy_project_dlls(photonvision_viewer)

# OpenCV DLL（仅 viewer 需要）
add_custom_command(TARGET photonvision_viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${OpenCV_ROOT}/x64/vc16/bin/opencv_world4120$<$<CONFIG:Debug>:d>.dll"
    $<TARGET_FILE_DIR:photonvision_viewer>
    COMMENT "Copying OpenCV DLL to build dir"
)

# 部署到 execute/（项目级 DLL 由 deploy_to_execute 处理，OpenCV 单独追加）
deploy_to_execute(photonvision_viewer)
add_custom_command(TARGET photonvision_viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${OpenCV_ROOT}/x64/vc16/bin/opencv_world4120$<$<CONFIG:Debug>:d>.dll"
    "${CMAKE_SOURCE_DIR}/execute"
    COMMENT "Copying OpenCV DLL to execute/"
)
