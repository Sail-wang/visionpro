---
name: system-architecture
description: photonvision+ 的系统设计：三进程架构（视觉核心 / SLAM / 服务后端）、帧所有权模型（FrameHub + shared_ptr）、Zenoh 契约与 QoS、消息层策略（保留 ROS2 IDL struct、不用 CDR）、迁移路线与已知坑。在实现或修改相机层、管线、SLAM、服务后端、消息层之前加载；改动架构后必须同步更新本文。
---

# photonvision+ 系统架构

> 本文是架构的唯一来源（single source of truth）。
> 实现前先读；改了架构就改本文，并在末尾「决策记录」追加一行。
> 标注「初始契约」的 key / 消息名可以在实现时调整，但改了必须同步本文。

## 0. 一句话概括

**三个进程 + 一条硬规则：原始图像永不过 Zenoh。**

| 进程 | 职责 | 不做什么 |
|---|---|---|
| **视觉核心** `photonvision-core`（单进程多线程） | 相机生命周期与取流、FrameHub 扇出、各管线（AprilTag / 标定 / 预览…） | 不做 Web、不存配置、不跑 SLAM |
| **SLAM** `photonvision-slam`（单进程） | 订阅多传感器观测（tags / IMU / 里程计 / 点云），融合，发布位姿 | 不碰像素、不碰相机 SDK |
| **服务后端** `photonvision-server` | Web API、配置持久化、编排（期望状态 → 两个进程）、预览转发 | 不在数据面上 |

浏览器前端（配置页 / 预览 / 标定向导 / 3D 视图）只和服务后端说话。

```
┌──────────────────────── 浏览器 ────────────────────────┐
│ 配置 / 实时预览(JPEG) / 标定向导 / SLAM 3D 视图          │
└──────────────▲─────────────────────────▲──────────────┘
       HTTP    │              WebSocket   │ 预览、位姿、状态
┌──────────────┴─────────────────────────┴──────────────┐
│ 服务后端  photonvision-server                           │
│  配置(YAML 原子写、版本化) / 编排 / 预览转发 / 日志      │
└──────────────▲─────────────────────────▲──────────────┘
   Zenoh：query(控制) / put(遥测、观测、位姿、编码预览)   ← 只有小消息
┌──────────────┴─────────────────────────┴──────────────┐
│ 视觉核心  photonvision-core          SLAM 进程 ◄── IMU / 轮速 / 点云（外部发布者）
│  CameraManager → 每相机 FrameHub      输入适配 → 融合 → 位姿 → Zenoh
│   HikCamare(RAII) → PixelLease          ▲
│        │ 扇出 ≤3（共享所有权）           │ TagObservation[]（每相机）
│   Pipeline: AprilTag ──────────────────┘
│             Calib / Preview(缩放+JPEG → Zenoh)
└────────────────────────────────────────────────────────┘
```

## 1. 怎么决定边界（方法论，以后加模块时照做）

1. **画数据流表**：列出每条边（生产者 → 消费者）的 B/s、msg/s、延迟预算、扇入扇出。
2. **按量级分三级，每级只允许一种传输方式**：

   | 量级 | 内容 | 传输 |
   |---|---|---|
   | GB/s | 原始帧（mono8 1.5–5 MB/帧，100–300 MB/s/相机） | **进程内**，共享所有权/借用，零拷贝 |
   | MB/s | 编码预览、调试图 | Zenoh，`congestion=DROP`，尽力而为 |
   | KB/s | 观测、位姿、状态、命令 | Zenoh pub / query |

3. **进程边界按故障隔离 + 依赖隔离切**，不按"模块"切：Web 崩溃不能杀相机；SLAM 崩溃不能杀相机；SDK / 语言 / 部署位置不同就是边界信号。
4. **线程边界按阻塞行为 + 并行预算切**：SDK 回调线程永不做重活也不阻塞；每条管线一个线程；SLAM 后端一个线程；OpenCV 内部线程数显式设置避免超订。
5. **每个边界只定义一个契约**（key、类型、频率、QoS、时间基），写进第 5 节的表。

本项目实测/估算的数据流表：

| 数据边 | 内容 | 量级 | 传输 |
|---|---|---|---|
| SDK → FrameHub | 原始帧 | 100–300 MB/s / 相机 | 进程内 `PixelLease` 借用 SDK 缓存 |
| FrameHub → ≤3 管线 | 同一帧 | 共享所有权，不复制 | `shared_ptr<const Frame>` + 每消费者最新槽 |
| AprilTag 管线 → SLAM | id / 角点 / 位姿 / 协方差 | ~100 B × 10–50 /s | Zenoh |
| IMU → SLAM | 角速度 / 加速度 | ~50 B × 200–1000 /s | Zenoh（BLOCK） |
| SLAM → 后端 / UI | 位姿、地图增量 | KB/s | Zenoh |
| 核心 → 后端预览 | JPEG | 50–200 KB × 10–30 /s | Zenoh（DROP） |
| 后端 ↔ 核心 / SLAM | 配置 / 命令 / 状态 | KB/s | Zenoh query + 状态 topic |

## 2. 帧所有权模型（热路径的核心）

```
MVS 驱动 ──DMA──► SDK 缓存节点 ──借用──► pv::Frame(meta + PixelLease)
                                              │ shared_ptr<const Frame>
                        ┌─────────────────────┼─────────────────────┐
                   FrameHub 槽(A)         槽(B)                 槽(C)
                   AprilTag 线程         Preview 线程           Calib 线程（按需）
```

- `pv::FrameMeta`：POD（seq、device_ts_ns、host_ts_ns、宽高、step、encoding、frame_id）。
- `pv::PixelLease`：像素所有权凭证，由相机层实现（析构 = 把缓存交还驱动）。
- **`FramePtr = std::shared_ptr<const pv::Frame>`**：最后一个引用释放时像素才归还 SDK。
- **FrameHub**：SDK 回调把帧 `publish()` 进来，hub 分发给每个已订阅消费者的「最新帧槽」（带 seq）。消费者 `take()` 拿最新帧，慢了就跳帧——实时视觉要低延迟不要完整性。
- **缓冲池容量 = Σ(每消费者最多持有帧数) + 槽位数 + 余量**。慢消费者占住缓存节点会让驱动停出图，所以必须对 `framesInFlight` 做看门狗。
- 管线拿到的是**只读视图**，需要别的像素格式（AprilTag 要 mono8、预览要 bgr8）就在自己线程里转换——格式转换成本远大于指针复制，不要为"省一次拷贝"放弃共享。

```cpp
// ❌ 错：独占所有权只能服务一个消费者；像素过总线再反序列化
pv::FramePtr f = ring->takeLatest();                       // 第二条管线拿不到
pub.put(photonvision::serialize_msg(image));               // 100–300 MB/s 过 Zenoh

// ✅ 对：共享所有权 + 每消费者最新槽；像素只在进程内
class IPipeline {
public:
    virtual void onFrame(const pv::Frame &frame) = 0;      // 只读借用，不复制像素
};
hub->subscribe(apriltag_pipeline);   // 槽 A
hub->subscribe(preview_pipeline);    // 槽 B
```

## 3. 管线模型

- `IPipeline`：`configure(cfg)` / `onFrame(frame)` / `start()` / `stop()` / `status()`。每条管线一个线程，内部阻塞只影响自己。
- **编译期注册表** `map<string, PipelineFactory>`：新管线 = 实现类 + 一行注册。接口保持窄（不跨边界传 STL），将来真要 DLL 插件再加 `extern "C"` 工厂；单进程多线程下 DLL 收益小、ABI 风险大。
- 每相机 ≤3 条管线，通常 1:1。
- **Preview 管线**：缩放 + JPEG → Zenoh（DROP）。这是 UI 看图像的唯一通道。
- **Calib 管线**：按需激活（不常驻抢缓存节点），输出 CameraInfo / 外参 → 后端持久化。多相机外参需要"按时间戳对齐的多相机同步抓帧"辅助。
- **AprilTag 管线**：输出 `pv_msgs/TagObservation[]`，语义类似 SLAM 前端（每帧一组观测，带精确时间戳与 `camera_id`）。选型、参数、坐标约定与 100 fps 性能预算见 `.github/skills/apriltag-detection-pose/SKILL.md`。
- 控制面：后端下发**期望状态**（SN→名字、分辨率、曝光、管线列表），核心回报**实际状态**（fps、丢帧、in-flight、管线健康）。启动/停止幂等。

## 4. SLAM 独立进程

独立理由：后期有 IMU / 轮速 / LiDAR / GPS 等外部传感器输入；地图会话独立于相机（重启相机配置不丢图）；SLAM 崩溃不影响取流。跨边界的数据只有百字节 × 几十 Hz，Zenoh 回环开销亚毫秒级，远小于多传感器融合的架构自由度。

- **输入适配层**：每种传感器一个 Zenoh 订阅 → 统一内部测量类型 → MPSC 队列。加一种传感器 = 写一个符合契约的发布者，SLAM 内部拓扑不变。
- 观测按**相机独立发布 + 精确时间戳 + `camera_id`**，由 SLAM 负责多相机关联；硬同步相机组只是可选增强。
- **QoS 分级**：观测可丢（DROP），IMU / 里程计不可丢（BLOCK）。一个进程两种订阅策略。
- CameraInfo / 外参是**静态资源**：启动发一次 + queryable 可拉取。
- 输出：`geometry_msgs/PoseWithCovarianceStamped`（或 `nav_msgs/Odometry`）+ 地图增量。
- 生命周期由后端编排：启动 / 停止 / 重置 / 保存地图都是命令，和相机配置一起版本化。

## 5. 进程间契约（初始契约）

| Key | 类型 | 方向 | 频率 / 大小 | QoS | 备注 |
|---|---|---|---|---|---|
| `pv/cameras/{id}/preview` | JPEG 字节 | core → server | 10–30 Hz, 50–200 KB | DROP | 只走编码流 |
| `pv/cameras/{id}/info` | `sensor_msgs/CameraInfo` | core → any | 静态 | 发一次 + queryable | 内参；外参也放这 |
| `pv/slam/in/tags` | `pv_msgs/TagObservation[]` | core → slam | 10–50 Hz, ~百字节 | DROP | 每相机一个 key 或带 `camera_id` |
| `pv/slam/in/imu` | `sensor_msgs/Imu` | driver → slam | 200–1000 Hz | **BLOCK** | 积分需要连续性 |
| `pv/slam/in/odom` | `nav_msgs/Odometry` | driver → slam | 50–200 Hz | BLOCK | 可选 |
| `pv/slam/in/points` | `sensor_msgs/PointCloud2` | driver → slam | 10 Hz, MB 级 | DROP | 可选；大消息需单独评估链路 |
| `pv/slam/out/pose` | `geometry_msgs/PoseWithCovarianceStamped` | slam → any | 30–200 Hz | BLOCK | UI、后端都订阅 |
| `pv/ctrl/cameras` | 期望状态（JSON） | server → core | 变更时 | query | |
| `pv/state/cameras` | 实际状态 / 遥测 | core → server | 1–5 Hz | pub | |
| `pv/ctrl/slam` | 启停 / 重置 / 保存 | server → slam | 变更时 | query | |

`pv_msgs/TagObservation`（IDL 待定稿）：`header`、`camera_id`、`id`、`corners[4]`（像素坐标）、`pose`（相机系）、`covariance`、`decision_margin`、`hamming`。

## 6. 消息层策略

- **保留 ROS2 IDL 作为唯一来源**，fastddsgen 生成 struct 原样用。
- **不编译 CDR**：生成的 `*CdrAux.hpp/.ipp` 与 `photonvision_msg_utils.h` 不再链入。struct 头文件本身只依赖标准库 + header-only 的 `fixed_size_string.hpp`，去 CDR 零成本。
- 跨进程序列化按量级选：控制面 JSON（可调试）；观测 / 位姿用紧凑 POD（参考 `camera_image_msg.h` 的 `#pragma pack` 风格）。
- **热路径不用 `sensor_msgs/Image`**：它的 `data` 是 `std::vector<uint8_t>`，意味着堆分配 + 整帧拷贝。热路径只用 `pv::FrameMeta` + `PixelLease`。
- 代价：失去与 ROS2 DDS 的直接互操作；将来要接 ROS2 机器人再加一个桥接进程。

## 7. 时间基准

- 跨进程没有共享的 `steady_clock`，**契约里的时间戳一律是系统时间（Unix ns）**。
- 相机：设备 tick × `DeviceTimestampIncrement` + 锁存法标定的 offset（现有 `TimestampState`）。只在启动时标 30 次不够，多相机 SLAM 需要**持续估计 offset / drift**。
- IMU / 里程计驱动必须映射到同一时间基；跨机器时再上 PTP。
- 多传感器融合的成败多半在时间同步，不在算法。

## 8. 当前代码状态（2026-12-04）

**已有且应保留**
- `publisher/hikcamare.{hpp,cpp}`：分层 RAII（MvsRuntime → DeviceList → DeviceSession → Grabber → HikCamare）、在途帧记账 `holdFrame/releaseFrame`、`TimestampState`、借用 SDK 缓存的零拷贝 payload（前缀 + 分片）。
- 主仓库 `ring-buffer-pipeline` 分支（未提交）：`publisher/protocol/protocol.h` 的 `pv::Frame` / `FrameMeta` / `PixelLease` / `FrameSink`，以及 `frame_ring.{h,cpp}`。
- `msg/`：fastddsgen 4.3.0 生成的 `builtin_interfaces/Time`、`std_msgs/Header`、`sensor_msgs/{CameraInfo,Image,RegionOfInterest}`。

**差距**
- `FramePtr = unique_ptr<const Frame>` 是独占所有权，`FrameRing` 只服务单消费者：做不了 ≤3 管线扇出，也做不了 N→1。
- 没有管线抽象、没有 SLAM、没有服务后端、没有 `TagObservation`、没有多相机同步。
- Zenoh 路径上 CameraInfo 与图像每帧发到同一个 key；`viewer/main.cpp` 一帧约 4 次整帧拷贝（`as_vector` → `deserialize` 进 vector → `cvtColor/clone` → `latest().clone()`）。
- 依赖位置：zenoh-c `D:/3rd-lib/zenoh-c`、zenoh-cpp `D:/3rd-lib/zenoh-cpp`、fastcdr / yaml-cpp 走 vcpkg、MVS SDK `C:/Program Files (x86)/MVS/Development`。

## 9. 迁移路线（按序）

1. `FramePtr` → `shared_ptr<const Frame>`；`FrameRing` → `FrameHub`（每消费者最新槽 + seq + 统计）。
2. `HikCamare` 的 sink 换成 FrameHub，去掉相机层对 Zenoh publisher 的依赖。
3. `IPipeline` + 注册表 + 线程包装；先做 Preview（缩放 + JPEG → Zenoh DROP）和 AprilTag。
4. 定稿 `pv_msgs` IDL，fastddsgen 生成 struct，不编译 CdrAux。
5. SLAM 进程骨架：订阅适配 + MPSC + 后端 + 位姿发布。
6. 服务后端：HTTP + YAML 配置 + Zenoh query 客户端；前端 SPA。
7. `viewer` 改为订阅编码预览，降级为调试工具。

## 10. 动手前先做的验证

1. FrameHub 扇出到 3 条空管线的 CPU / 丢帧 / in-flight 峰值。
2. 现有 Zenoh 回环路径 vs 编码预览的 CPU / 延迟。
3. 缓冲池容量公式（Σ 消费者持有 + 槽位 + 余量）实测，确认驱动不因饥饿停流。
4. 双相机拍同一闪烁源，测 offset / drift，决定标定周期。

## 11. 已知坑

- **zenoh-c 共享内存 API 还在 `Z_FEATURE_UNSTABLE_API` 后面**（`D:\3rd-lib\zenoh-c\include\zenoh_commons.h:226`）。稳定前不要把关键路径押在 SHM 上。
- 慢消费者占满 SDK 缓存节点 → 驱动停出图。靠缓冲池公式 + `framesInFlight` 看门狗。
- Windows SDK 的 `interface` 宏与 `zenoh.hxx` 冲突：先包含 `MvCameraControl.h` 再包含 zenoh（`publisher/main.cpp` 已如此）。
- `cv::setNumThreads` 必须显式设置，否则每条管线各自拉满 OpenCV 线程池导致超订。
- `serialize_msg_prefix` 的零拷贝技巧依赖"最后一个成员是空字节序列且位于缓冲末尾"，只对那种消息形状成立，不要盲目推广。
- CameraInfo 不要和图像同 key 每帧发。
- OpenCV 的 AprilTag 字典与官方打印图相差 180°，两库的标签坐标系也差一个 `diag(1,-1,-1)`；混用库与打印图前先按 `apriltag-detection-pose` skill 验证朝向。

## 12. 决策记录

| # | 日期 | 决策 | 理由 | 状态 |
|---|---|---|---|---|
| 1 | 2026-12-04 | 像素不出进程；Zenoh 只做边界 | 100–300 MB/s/相机，序列化 + 回环是 CPU 与延迟黑洞 | 已定 |
| 2 | 2026-12-04 | SLAM 独立进程（修订：原计划放核心进程线程） | 多传感器输入、地图会话独立、故障隔离 | 已定 |
| 3 | 2026-12-04 | 帧共享所有权 + 每消费者最新槽 | ≤3 管线扇出、允许跳帧 | 已定 |
| 4 | 2026-12-04 | 保留 ROS2 IDL struct，不编译 CDR | 去依赖成本低，IDL 单一来源 | 已定 |
| 5 | 2026-12-04 | 管线编译期注册表 | 单进程多线程下 DLL 收益小 | 已定 |
| 6 | 2026-12-04 | 配置 YAML + 原子写 + 版本号 | 数据量小，已有 yaml-cpp | 已定 |

## 13. 如何更新本文

- 改了进程划分 / 所有权模型 / 契约表 / 消息策略 → 改对应章节 + 决策记录追加一行（不改历史行）。
- 新增或改名 Zenoh key → 同步第 5 节表格。
- 新发现的坑 → 第 11 节，一句话 + 位置。
- "当前代码状态"在第 8 节，随里程碑更新。
