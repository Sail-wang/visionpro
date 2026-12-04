# 管线框架：IPipeline / Context / Registry / Runner
add_library(photonvision_pipeline STATIC
    pipeline.cpp
    pipeline.h
)
pv_target_common(photonvision_pipeline)
target_include_directories(photonvision_pipeline PUBLIC "${CMAKE_SOURCE_DIR}")
target_link_libraries(photonvision_pipeline PUBLIC photonvision_core_common photonvision_protocol photonvision_platform nlohmann_json::nlohmann_json)
