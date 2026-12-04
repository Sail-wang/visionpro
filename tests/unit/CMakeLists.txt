# 单元测试：纯逻辑模块，不依赖硬件。各模块落地时在此登记。
pv_add_test(frame_hub_test frame_hub_test.cpp)
target_link_libraries(frame_hub_test PRIVATE photonvision_protocol)

pv_add_test(wire_test wire_test.cpp)
target_link_libraries(wire_test PRIVATE photonvision_wire)

pv_add_test(device_registry_test device_registry_test.cpp)
target_link_libraries(device_registry_test PRIVATE photonvision_discovery)

pv_add_test(platform_test platform_test.cpp)
target_link_libraries(platform_test PRIVATE photonvision_platform)


