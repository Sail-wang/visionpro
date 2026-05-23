project(photonvision_publisher LANGUAGES CXX)

set(MVS_SDK_ROOT "C:/Program Files (x86)/MVS/Development")
set(MVS_INCLUDE_DIR "${MVS_SDK_ROOT}/Includes")
set(MVS_LIB_DIR     "${MVS_SDK_ROOT}/Libraries/win64")
find_library(MVS_LIB NAMES MvCameraControl PATHS "${MVS_LIB_DIR}" REQUIRED NO_DEFAULT_PATH)

add_executable(photonvision_publisher main.cpp)

target_include_directories(photonvision_publisher PRIVATE
    "${MVS_INCLUDE_DIR}"
    "${CMAKE_SOURCE_DIR}"
)

target_compile_options(photonvision_publisher PRIVATE /utf-8)
target_compile_definitions(photonvision_publisher PRIVATE ZENOHC_DYN_LIB)

target_link_libraries(photonvision_publisher PRIVATE
    zenohcxx::zenohc
    photonvision_msg
    "${MVS_LIB}"
)

add_custom_command(TARGET photonvision_publisher POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${zenohc_ROOT}/bin/zenohc.dll"
        $<TARGET_FILE_DIR:photonvision_publisher>
    COMMENT "Copying zenohc.dll to build dir"
)

add_custom_command(TARGET photonvision_publisher POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/execute"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:photonvision_publisher>
        "${CMAKE_SOURCE_DIR}/execute"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${zenohc_ROOT}/bin/zenohc.dll"
        "${CMAKE_SOURCE_DIR}/execute"
    COMMENT "Copying photonvision_publisher to execute/"
)