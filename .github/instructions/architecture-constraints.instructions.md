---
description: photonvision+ 架构硬约束。编辑本仓库的 C++ / IDL 源码时自动加载；完整设计、契约表与迁移路线见 system-architecture skill。
applyTo: '**/*.{h,hpp,cpp,cc,cxx,idl}'
---

# 架构硬约束（不可协商）

完整设计见 `.github/skills/system-architecture/SKILL.md`；实现相机层、管线、SLAM、服务后端、消息层之前先读它。

1. **原始像素不出视觉核心进程。** Zenoh 只承载控制面、遥测、观测/位姿、编码预览（KB～MB/s）。不要把 `sensor_msgs/Image` 或任何整帧像素放进 Zenoh payload。
2. **帧是共享只读所有权**：`std::shared_ptr<const pv::Frame>`，经 FrameHub 扇出到每条管线各自的「最新帧槽」。管线只拿只读视图，不复制像素；需要别的像素格式在自己线程里转换。
3. **SDK 缓存节点是有限资源**：任何持有帧超过一帧处理时间的代码都要有上限；`framesInFlight` 看门狗不能删。
4. **管线之间、进程之间只传小消息**：观测、位姿、状态。管线不直接互调；SLAM 只通过 Zenoh 拿观测。
5. **消息类型以 ROS2 IDL 为唯一来源**：fastddsgen 的 struct 可以直接用，但不要再链入 `*CdrAux.*` / `photonvision_msg_utils.h`。热路径只用 `pv::FrameMeta` + `PixelLease`。
6. **跨进程时间戳一律系统时间（Unix ns）**，契约里写明时钟与单位。
7. **改了架构就改 skill 文档**，并在其「决策记录」追加一行。
