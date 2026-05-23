project(photonvision_viewer LANGUAGES CXX)

set(OpenCV_ROOT "D:/3rd-lib/opencv/build")
list(APPEND CMAKE_PREFIX_PATH "${OpenCV_ROOT}")
find_package(OpenCV REQUIRED)

add_executable(photonvision_viewer main.cpp)

target_include_directories(photonvision_viewer PRIVATE "${CMAKE_SOURCE_DIR}")

target_compile_options(photonvision_viewer PRIVATE /utf-8)
target_compile_definitions(photonvision_viewer PRIVATE ZENOHC_DYN_LIB)

target_link_libraries(photonvision_viewer PRIVATE
    zenohc::lib
    ${OpenCV_LIBS}
    photonvision_msg
)

add_custom_command(TARGET photonvision_viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${zenohc_ROOT}/bin/zenohc.dll"
        $<TARGET_FILE_DIR:photonvision_viewer>
    COMMENT "Copying zenohc.dll to build dir"
)

add_custom_command(TARGET photonvision_viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${OpenCV_ROOT}/x64/vc16/bin/opencv_world4120$<$<CONFIG:Debug>:d>.dll"
        $<TARGET_FILE_DIR:photonvision_viewer>
    COMMENT "Copying opencv_world dll to build dir"
)

add_custom_command(TARGET photonvision_viewer POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/execute"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:photonvision_viewer>
        "${CMAKE_SOURCE_DIR}/execute"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${zenohc_ROOT}/bin/zenohc.dll"
        "${CMAKE_SOURCE_DIR}/execute"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${OpenCV_ROOT}/x64/vc16/bin/opencv_world4120$<$<CONFIG:Debug>:d>.dll"
        "${CMAKE_SOURCE_DIR}/execute"
    COMMENT "Copying photonvision_viewer to execute/"
)
