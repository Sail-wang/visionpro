# 单元 / 集成测试。先定义助手，再加入子目录（CMake 函数只在定义之后可见）。
find_package(GTest CONFIG REQUIRED)

# 统一的测试注册助手：源文件 + 链接库
function(pv_add_test name)
    add_executable(${name} ${ARGN})
    pv_target_common(${name})
    target_link_libraries(${name} PRIVATE GTest::gtest GTest::gtest_main)
    target_include_directories(${name} PRIVATE "${CMAKE_SOURCE_DIR}")
    copy_runtime_dlls(${name}) # zenohc.dll 等，保证脱离 PATH 也能跑
    add_test(NAME ${name} COMMAND ${name})
endfunction()

foreach(sub unit integration)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${sub}/CMakeLists.txt")
        add_subdirectory(${sub})
    endif()
endforeach()
