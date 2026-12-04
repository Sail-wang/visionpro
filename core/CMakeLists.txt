# core/ 顶层：按存在性加入子库；photonvision-core 可执行文件在 app/ 落地后加入
foreach(sub common discovery camera pipeline control telemetry app pipelines)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${sub}/CMakeLists.txt")
        add_subdirectory(${sub})
    endif()
endforeach()
