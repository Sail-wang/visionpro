---
description: photonvision+ 架构硬约束。编辑本仓库的 C++ / IDL 源码时自动加载；完整设计、契约表与迁移路线见 system-architecture skill。
applyTo: '**/*.{h,hpp,cpp,cc,cxx,idl}'
---

# 架构硬约束（不可协商）

完整设计见 `.github/skills/system-architecture/SKILL.md`；实现相机层、管线、SLAM、服务后端、消息层之前先读它。

1. **原始像素不出视觉核心进程。** Zenoh 只承载控制面、遥测、观测/位姿、编码预览（MJPEG 默认 / H.264 可选）。不要把 `sensor_msgs/Image` 或任何整帧像素放进 Zenoh payload。
2. **帧是共享只读所有权**：`std::shared_ptr<const pv::Frame>`，经环形 FrameHub（`std::array` 槽，槽数 < SDK 节点数）扇出，每个消费者一个只读 Cursor。管线只拿只读视图，不复制像素；需要别的像素格式在自己线程里转换。
3. **SDK 缓存节点是有限资源**：任何持有帧超过一帧处理时间的代码都要有上限；`framesInFlight` 看门狗不能删。
4. **相机以序列号为主键**（配置、状态、Zenoh key、日志）。`MV_CC_EnumDevices` 只能在控制线程调用，结果立刻深拷贝进 `map<sn, DeviceInfo>`，之后不引用 SDK 列表内存。
5. **管线之间、进程之间只传小消息**：观测、位姿、状态。管线不直接互调；SLAM 只通过 Zenoh 拿观测。外参归 SLAM 在线优化，Calib 管线只管内参。
6. **Zenoh 热路径载荷是裸字节**（`libs/wire` 的 POD，`static_assert(sizeof)` 固定布局，只用 `memcpy` 访问）；JSON/YAML 只用于控制面与前端。IDL 取自 ROS2 上游 `common_interfaces`；不要链入 `*CdrAux.*` / `photonvision_msg_utils.h`（只给将来的 ROS2 桥接进程用）。热路径不用 `sensor_msgs/Image`。
7. **跨进程时间戳一律 Unix ns（UTC），由 PTP 域 0 锁定**；相机观测必须带 `clock_valid`；TAI↔UTC 只在驱动边界换算。
8. **配置的写入者只有 server**。core / slam 只读配置（可缓存副本），标定与状态结果通过响应回传，不写文件。
9. **平台代码集中在 `libs/platform/`**；业务代码不出现 `#ifdef _WIN32`。ffmpeg/libavcodec 只允许被 `libs/video/` 引用；MVS SDK 只允许被 `camera/hik/` 引用。
10. **改了架构就改 skill 文档**，并在其「决策记录」追加一行；模块内部细节改 `docs/architecture/` 对应文档。
