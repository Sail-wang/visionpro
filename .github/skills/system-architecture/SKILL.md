---
name: system-architecture
description: photonvision+ 的系统设计：三进程架构（视觉核心 / SLAM / 服务后端）、环形 FrameHub 帧所有权模型、相机序列号主键与重连、Zenoh 裸字节载荷与 QoS、MJPEG/H.264 懒加载预览、因子图 SLAM、PTP 时间域、5×1440×1080@120 负载预算（Radxa Q8B / Ultra 7 155H）、迁移路线与已知坑。在实现或修改相机层、管线、SLAM、服务后端、消息层之前加载；改动架构后必须同步更新本文。
---

# photonvision+ 系统架构

> 本文是架构的唯一来源（single source of truth）。
> 实现前先读；改了架构就改本文，并在末尾「决策记录」追加一行。
> 标注「初始契约」的 key / 消息名可以在实现时调整，但改了必须同步本文。

## 模块细化文档

本文只给全局约束与契约。每个模块的内部结构、接口、线程、失败处理见 `docs/architecture/`：

| 文档 | 内容 |
|---|---|
| [README.md](../../../docs/architecture/README.md) | 目录结构、进程/线程总表、里程碑 |
| [10-vision-core.md](../../../docs/architecture/10-vision-core.md) | core：ICamera、CameraManager 对账、FrameHub、CameraClock、控制面、遥测 |
| [20-pipelines.md](../../../docs/architecture/20-pipelines.md) | 管线框架、Preview（MJPEG 默认 / H.264 懒加载）/ AprilTag / Calibration（ChArUco 内参） |
| [30-slam.md](../../../docs/architecture/30-slam.md) | slam：适配器、队列、时间模型、EKF/固定滞后、地图 |
| [40-server.md](../../../docs/architecture/40-server.md) | server：REST/WS API、配置存储、进程编排、预览转发 |
| [50-messages.md](../../../docs/architecture/50-messages.md) | `idl/`、代码生成、POD 线格式、演进规则 |
| [60-engineering.md](../../../docs/architecture/60-engineering.md) | 线程、Status、日志、测试、CMake、部署、落地任务 |
| [70-capacity.md](../../../docs/architecture/70-capacity.md) | **负载预算**：5×1440×1080@120 的带宽/内存/线程/编码器，Radxa Q8B 与 Ultra 7 155H 的可行性 |
| [80-time-sync.md](../../../docs/architecture/80-time-sync.md) | **PTP 时间域**：域选择、TAI/UTC、各平台同步状态、`clock_valid` 判定 |

## 0. 一句话概括

**三个进程 + 一条硬规则：原始图像永不过 Zenoh。**

### 0.1 系统级前提（来自用户建议，设计必须满足）

| 项 | 内容 | 设计影响 |
|---|---|---|
| 多机协同 | 多台机器通过 **PTP 做硬件局域网时间同步** | 跨进程/跨机器时间戳一律 **PTP 域内的 TAI/Unix ns**；必须明确时间域（PTP 域号、是否 TAI vs UTC 的偏移）；SLAM 要能接其他机器的观测 |
| 最高负载 | **4–5 台同款相机，1440×1080@120 fps** | 单相机 mono8 = 186 MB/s，5 台 ≈ 930 MB/s 像素流量；内存/带宽/线程预算见 `docs/architecture/70-capacity.md` |
| 目标硬件 | **Radxa Q8B（ARM）** 与 **Intel Core Ultra 7 155H（x86-64）** | 代码必须可移植：无 MSVC 专属特性、`#pragma pack` + `static_assert` 固定布局、ARM 下小端序一致；ARM 侧硬件编码器用 V4L2/ rockchip MPP，x86 侧用 libmfx/QSV |
| 软件平台 | **Windows + Linux** | SDK 句柄路径、进程监管、线程命名都要有平台分支；MVS SDK 两平台都有 |

### 0.2 进程职责

| 进程 | 职责 | 不做什么 |
|---|---|---|
| **视觉核心** `photonvision-core`（单进程多线程） | 相机生命周期与取流、FrameHub 扇出、各管线（AprilTag / 标定 / 预览…） | 不做 Web、不存配置、不跑 SLAM |
| **SLAM** `photonvision-slam`（单进程） | 订阅多传感器观测（tags / IMU / 里程计 / 点云），融合，发布位姿 | 不碰像素、不碰相机 SDK |
| **服务后端** `photonvision-server` | Web API、配置持久化、编排（期望状态 → 两个进程）、预览转发 | 不在数据面上 |

浏览器前端（配置页 / 预览 / 标定向导 / 3D 视图）只和服务后端说话。

```
┌──────────────────────── 浏览器 ────────────────────────┐
│ 配置 / 实时预览(MJPEG；H.264 via WebCodecs) / 标定向导 / SLAM 3D 视图 │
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
│             Calib(内参) / Preview(缩放+MJPEG/H.264 → Zenoh，懒加载)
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
| SDK → FrameHub | 原始帧 1440×1080 mono8 | 186 MB/s / 相机（1.55 MB × 120） | 进程内 `PixelLease` 借用 SDK 缓存 |
| FrameHub → ≤3 管线 | 同一帧 | 共享所有权，不复制 | `shared_ptr<const Frame>` + 每消费者槽 |
| AprilTag 管线 → SLAM | id / 角点 / 位姿 / 协方差 | ~220 B × tag 数 × 120 /s / 相机 | Zenoh（裸字节，DROP） |
| IMU → SLAM | 角速度 / 加速度 | ~50 B × 200–1000 /s | Zenoh（BLOCK） |
| SLAM → 后端 / UI | 位姿、地图增量 | KB/s | Zenoh |
| 核心 → 后端预览 | **MJPEG**（默认，720p ≤60 fps）/ H.264 | 11–13 Mbit/s（MJPEG，可直接丢帧）/ 4–8 Mbit/s（H.264）| Zenoh（DROP），**懒加载**：无订阅者时管线卸载 |
| 后端 ↔ 核心 / SLAM | 配置 / 命令 / 状态 | KB/s | Zenoh query + 状态 topic（JSON，给前端/人看） |

### 1.1 Zenoh 载荷与 QoS 原则

- **热路径载荷是裸字节**：收发双方编译同一份 IDL 生成的 struct（或 `libs/wire` 的 POD），**不带字段键、不序列化成文本**。首部 `PvHeader` 带 magic / version / kind / seq，便于抓包与演进。
- **JSON/YAML 只用于**：控制面（配置、命令、状态）与给前端展示的数据。可视性优先于体积。
- **QoS 分三档**，按数据语义选，不按进程选：

  | 档 | 用于 | Zenoh 设置 | 理由 |
  |---|---|---|---|
  | **最新帧语义** | preview（MJPEG/JPEG 可直接丢；H.264 必须连续）、tag 观测、状态快照 | `congestion=DROP`，`priority=RealTime`（preview）/`Data`（状态） | 旧数据没有价值，堵住不如丢 |
  | **不可丢** | IMU、里程计、配置下发 | `congestion=BLOCK`，`priority=Data` | 积分/配置需要连续性；生产者会背压 |
  | 请求/响应 | 命令、拉取配置、拉取地图 | query（自带可靠） | 天然一对一、可超时 |

- 订阅端一律 `history=Last`（只看最新）+ 回调里**只做反序列化 + 入队**；Zenoh 回调线程绝不阻塞。
- 更多细节见 `docs/architecture/50-messages.md`（线格式）与 `70-capacity.md`（带宽预算）。

## 2. 帧所有权模型（热路径的核心）

```
MVS 驱动 ──DMA──► SDK 缓存节点 ──借用──► pv::Frame(meta + PixelLease)
                                              │ shared_ptr<const Frame>
                                      FrameHub 环形槽 [0..N)，单写者
                                       │        │        │
                                 Cursor A    Cursor B   Cursor C   （每消费者一个只读游标）
                               AprilTag 线程  Preview 线程  Calib 线程（按需）
```

- `pv::FrameMeta`：POD（seq、device_ts_ns、host_ts_ns、宽高、step、encoding、frame_id）。
- `pv::PixelLease`：像素所有权凭证，由相机层实现（析构 = 把缓存交还驱动）。
- **`FramePtr = std::shared_ptr<const pv::Frame>`**：最后一个引用释放时像素才归还 SDK。
- **FrameHub 是一个固定槽位环形队列**（`std::array<Slot, N>`，N 编译期常量，槽位数 **< SDK 缓存节点数**，保证 hub 永远占不满驱动缓冲池、不会断流）：
  - `publish()`（SDK 回调线程）只写：把 `FramePtr` 放进当前槽，前进写指针；被覆盖槽里的旧 `shared_ptr` 在锁外析构 → 若是最后一个引用则 RAII 归还 SDK 缓存。
  - 管线读端是**只读游标**：每个消费者有自己的 `read_index`，`take()` 读游标处的 `shared_ptr`（拷贝一次引用计数），然后前进；若游标落后超过 N 帧则跳到最旧可用（跳帧计数）。
  - 没有任何引用的帧由 `shared_ptr` 的 RAII 自动释放，不需要手写 free。
  - 这种"单写多读环形队列"完全可以实现，条件是：**写者只有一个**（SDK 回调串行）、槽位是 `shared_ptr` 而不是帧本身、读者不修改槽。详见 `docs/architecture/10-vision-core.md` §6。
- **缓冲节点数 = 槽数 + 消费者数 + 余量(2)**；因为槽数 < 节点数，hub 永远不会把节点占满。慢管线最多只多占 1 个节点（它手里那一帧），所以断流风险由"消费者数"而不是"队列长度"决定。对 `framesInFlight` 保留看门狗。
- 管线拿到的是**只读视图**，需要别的像素格式（AprilTag 要 mono8、预览要 bgr8）就在自己线程里转换——格式转换成本远大于指针复制，不要为"省一次拷贝"放弃共享。

```cpp
// ❌ 错：独占所有权只能服务一个消费者；像素过总线再反序列化
pv::FramePtr f = ring->takeLatest();                       // 第二条管线拿不到
pub.put(photonvision::serialize_msg(image));               // 179 MB/s 过 Zenoh

// ✅ 对：共享所有权 + 环形 FrameHub（每消费者一个只读游标）；像素只在进程内
class IPipeline {
public:
    virtual void onFrame(const pv::Frame &frame) = 0;      // 只读借用，不复制像素
};
pv::FrameHub hub(/*slot_count=*/4);
pv::FrameHub::Cursor a(hub, pv::FrameHub::Cursor::Mode::LatestOnly);   // 给 apriltag
pv::FrameHub::Cursor b(hub, pv::FrameHub::Cursor::Mode::LatestOnly);   // 给 preview
```

## 3. 管线模型

- `IPipeline`：`configure(cfg)` / `onFrame(frame)` / `start()` / `stop()` / `status()`。每条管线一个线程，内部阻塞只影响自己。
- **编译期注册表** `map<string, PipelineFactory>`：新管线 = 实现类 + 一行注册。接口保持窄（不跨边界传 STL），将来真要 DLL 插件再加 `extern "C"` 工厂；单进程多线程下 DLL 收益小、ABI 风险大。
- **运行时开销最小化**：分辨率、裁剪、缩放目标、编码参数等在 `configure()` 时一次算好（LUT、`cv::Mat` 头、ROI）；`onFrame()` 内不做字符串比较、不分配堆内存、不查配置。
- 每相机 ≤3 条管线，通常 1:1。
- **Preview 管线**：缩放到 ≤720p（保持长宽比）→ **MJPEG（默认）/ H.264（可选）** 编码（见 §3.1）→ Zenoh。**懒加载**：没有订阅者时管线自动卸载（释放编码器与 hub 槽），有订阅者时再挂载。
- **Calib 管线**：只管**内参**（ChArUco），按需激活，输出 CameraInfo → server 持久化。**外参不在这里做**：见 §4.1。
- **AprilTag 管线**：输出 `pv_msgs/TagObservation[]` 到**带相机序列号的话题** `pv/cameras/{sn}/tags`，语义类似 SLAM 前端（每帧一组观测，带精确时间戳）。选型、参数、坐标约定与 100 fps 性能预算见 `apriltag-detection-pose` skill。
- 控制面：后端下发**期望状态**（SN→名字、分辨率、曝光、管线列表），核心回报**实际状态**（fps、丢帧、in-flight、管线健康）。启动/停止幂等。

### 3.1 Preview：MJPEG 默认 / H.264 可选

- **`encoding: mjpeg`（默认）**：core 用 OpenCV `imencode` 直接出 JPEG（`quality` 默认 80，960×720 约 45–55 KB/帧、5–8 ms），发布 `JpegFrame`（`PvHeader(kind=Jpeg)` + JPEG 字节）到 `pv/cameras/{sn}/preview`。浏览器 `createImageBitmap` 直接画。**每帧独立，丢帧不花屏**，这是预览的主路径。
- **`encoding: h264`（低带宽/测试项）**：优先平台硬件。x86/Intel 155H → `h264_qsv`（libmfx/oneVPL）；Windows 也可 `h264_mf`；ARM/Radxa → rockchip MPP / V4L2；全部失败再回退 `libx264`（`preset=ultrafast`）。本机 ffmpeg 8.0.1 已带 `h264_qsv / h264_mf / h264_nvenc / libx264`。封装为 Annex-B 每帧一段（IDR 段带 SPS/PPS），浏览器用 WebCodecs `VideoDecoder` 解。GOP 30 帧，端到端目标 <100 ms。
- **H.264 的硬约束**：server 必须按 `seq` 连续转发；新订阅者从**最近**的 IDR 开始；一旦缺口就跳到下一个 IDR。`broadcastThread` 用 5 ms 轮询 + 每会话游标，禁止"每 tick 只取最新一段"（会把 60 fps 抽成 10 fps，并让 P 帧失去参考 → 动态鬼影）。
- 带宽：720p30 MJPEG ≈ 11–13 Mbit/s / 相机（5 台约 60 Mbit/s）；H.264 4–8 Mbit/s / 相机。
- 订阅者检测：Zenoh `Subscriber` 声明时发布端可收到 `Z_EVENT_SUBSCRIBER` 通告；Preview 管线据此决定启停（去抖 1 s，避免抖动）。
- WS 二进制帧带 1 字节 `mode`（0=H264Segment，1=JpegFrame），详见 `docs/architecture/40-server.md` §6。

## 4. SLAM 独立进程

独立理由：后期有 IMU / 轮速 / LiDAR / GPS 等外部传感器输入；地图会话独立于相机（重启相机配置不丢图）；SLAM 崩溃不影响取流。跨边界的数据只有百字节 × 几十 Hz，Zenoh 回环开销亚毫秒级，远小于多传感器融合的架构自由度。

### 4.1 外参归属：SLAM 负责，core 只管内参

- 相机管线只对相机负责 → **内参**（焦距、主点、畸变）由标定管线产出。
- **外参（相机→机体）** 由设计值给出（CAD/机械图纸），作为 SLAM 状态中的**可优化变量**在线微调（见 `docs/architecture/30-slam.md` §6）。这样：
  - 不需要"同一时刻多相机图像"的同步抓帧流程（时间戳已由 PTP/时钟对齐，SLAM 用观测时间戳做关联即可）；
  - 机械安装误差、震动漂移由 SLAM 自己吸收；
  - 相机管线零改动。
- 若将来需要**离线精确外参标定**（例如安装后一次性精修），由 SLAM 提供 `refine_extrinsics` 命令：收集一段时间的多相机 tag 观测，固定内参只优化外参。这是 SLAM 的功能，不是管线。

- **输入适配层**：每种传感器一个 Zenoh 订阅 → 统一内部测量类型 → MPSC 队列。加一种传感器 = 写一个符合契约的发布者，SLAM 内部拓扑不变。
- 观测按**相机序列号**发布：`pv/cameras/{sn}/tags`，SLAM 用序列号查外参。
- **QoS 分级**：观测可丢（DROP），IMU / 里程计不可丢（BLOCK）。一个进程两种订阅策略。
- CameraInfo / 外参是**静态资源**：启动发一次 + queryable 可拉取。
- 输出：`geometry_msgs/PoseWithCovarianceStamped`（或 `nav_msgs/Odometry`）+ 地图增量。
- **多机协同**：其他机器上的 core 用同样的 key 空间发布 tag 观测（PTP 对齐时间戳），SLAM 可以跨机器融合；`camera_id` 中带主机标识（`host_id/sn`）避免冲突。
- 生命周期由后端编排：启动 / 停止 / 重置 / 保存地图都是命令，和相机配置一起版本化。
- **估计器**：v1 用因子图最小实现（见 `docs/architecture/30-slam.md` §6），或封装好的第三方库（GTSAM / Ceres 后端）。

## 5. 进程间契约（初始契约）

Key 空间以**相机序列号**为主键（用户可见名只做别名，避免改名导致订阅断裂）。

| Key | 类型 | 方向 | 频率 / 大小 | QoS | 备注 |
|---|---|---|---|---|---|
| `pv/cameras/{sn}/preview` | JpegFrame（kind=Jpeg）或 H.264 Annex-B 段（PvHeader + NAL） | core → any | ≤60 Hz, 720p | DROP, RealTime | 懒加载，无订阅者时管线卸载 |
| `pv/cameras/{sn}/tags` | `TagObservationArray`（裸 POD） | core → any | ≤120 Hz, ~220 B × tags | DROP, Data | SLAM 与其他机器都订阅 |
| `pv/cameras/{sn}/info` | `CameraInfo`（裸 POD）+ JSON 镜像 | core → any | 变更时 + queryable | 可靠 | 内参、时钟状态 |
| `pv/slam/in/imu` | `Imu`（裸 POD） | driver → slam | 200–1000 Hz | **BLOCK** | 积分需要连续性 |
| `pv/slam/in/odom` | `Odometry`（裸 POD） | driver → slam | 50–200 Hz | BLOCK | 可选 |
| `pv/slam/out/pose` | `PoseWithCovarianceStamped`（裸 POD）+ JSON 镜像 | slam → any | 30–200 Hz | BLOCK | UI 用 JSON 镜像 |
| `pv/discovery` | 设备发现事件（JSON） | core → server | 事件 | 可靠 | 新相机 / 离线 / 重连，见 §5.1 |
| `pv/server/config/desired` | 期望状态（JSON） | server ↔ core | 启动 + 变更 | query | core 启动反拉 |
| `pv/ctrl/core` | 命令（JSON） | server → core | 变更时 | query | |
| `pv/state/core` | 实际状态 / 遥测（JSON） | core → any | 1–5 Hz | pub, Data | |

### 5.1 设备发现与序列号主键

- **所有对相机的识别以序列号（SN）为主键**：配置、运行时状态、Zenoh key、日志、持久化全部用 SN；用户给的名字只是显示别名。
- `MV_CC_EnumDevices` **只能在一个线程调用**（SDK 头文件注明多线程枚举会释放/申请列表内存）。core 里由 **CameraManager 的控制线程独占**；枚举结果拷贝到 `map<serial, DeviceInfo>`（`DeviceInfo` 是我们自己的 POD，从 `MV_CC_DEVICE_INFO` 深拷贝字符串），之后所有查询走 map，不再碰 SDK 的列表内存。
- **新相机发现**：优先监听 USB 热插拔（Windows `WM_DEVICECHANGE` / `CM_Register_Notification`，Linux `udev` netlink），不可用则 1–2 Hz 轮询枚举（成本可接受）。发现新 SN → 写入 map → 发布 `pv/discovery {event:"added", sn, vendor, model, transport}` → server 展示给用户（"发现未配置相机"），用户在页面上把它绑定到一个 `id` 并配置管线后，server 下发期望状态。
- **离线/重连**：参考 `MVS/Samples/C++/General/ReconnectDemo`——注册 `MV_CC_RegisterExceptionCallBack`，收到 `MV_EXCEPTION_DEV_DISCONNECT` 后关闭句柄、循环重新枚举并按 SN 比对、重开、重新注册回调、恢复取流。我们不照搬 demo 的"在回调里死循环"，而是把事件转成状态机迁移（见 `10-vision-core.md` §5）。

`pv_msgs/TagObservation`（IDL 待定稿）：`tag_id`、`family`、`corners[4]`、`pose`（相机系）、`covariance`、`decision_margin`、`hamming`；外层 `TagObservationArray` 带 `stamp_ns`、`sn[32]`、`clock_valid`。

## 6. 消息层策略

- **保留 ROS2 IDL 作为唯一来源**：`.idl` 文件直接取自 ROS2 `common_interfaces`（Apache-2.0，上游已有现成资源），自建消息（`pv_msgs`）按同样风格手写。构建期生成 struct。
- **不编译 CDR**：生成的 `*CdrAux.hpp/.ipp` 与 `photonvision_msg_utils.h` 不再链入。struct 头文件本身只依赖标准库 + header-only 的 `fixed_size_string.hpp`，去 CDR 零成本。
- **Zenoh 载荷 = 裸字节**：收发双方编译同一份 struct / POD，直接 `memcpy` 字段，**不带键名、不转文本**。热路径（tags / imu / pose / h264）全是裸字节；**JSON/YAML 只用于控制面与前端展示**。
- **热路径不用 `sensor_msgs/Image`**：它的 `data` 是 `std::vector<uint8_t>`，意味着堆分配 + 整帧拷贝。热路径只用 `pv::FrameMeta` + `PixelLease`。
- 代价：失去与 ROS2 DDS 的直接互操作；将来要接 ROS2 机器人再加一个桥接进程。

## 7. 时间基准

- **时间域**：整条链路（相机、IMU、其他机器）统一到一个 **PTP 域**（默认 domain 0，`ptp4l` / Windows `PTP` 服务）。PTP 硬件时间戳交换机/网卡是前提；所有主机 `CLOCK_REALTIME` 被 `phc2sys`/PTP 服务锁定到 PTP 时钟。
- **表示**：契约里统一用 **Unix ns（UTC，含闰秒偏移）**，因为相机 SDK 的 `DeviceTimestampLatch` 对齐的就是主机 `system_clock`。PTP 的 TAI 与 UTC 相差固定 37 s（2026 年），**换算只在驱动边界做一次**，进程内部不出现 TAI。
- 相机：`dev_ts_ns = ticks × ns_per_tick`（`ns_per_tick` 用 `DeviceTimestamp/DeviceUptime` 比值求，double；GenICam 标注可能是 tick 频率而非 ns/tick）。主偏移用**水印时戳（曝光结束）做锚点**：`offset = min(host_arrival − wm_abs)` 滑动窗口，p95 0.12–0.17 ms；锁存法单独用 p50 0.75–1.5 ms，只做降级。设备漂移 +2.4～3.0 ppm（≈220 ms/天），用 offset-vs-time 线性拟合补偿。细节见 `10-vision-core.md` §7 与 `hikvision-timestamp-sync` skill。
- IMU / 里程计驱动必须映射到同一时间基；多机时各主机 PTP 锁定后，时间戳直接可比。
- **每条观测带 `clock_valid`**：主机 PTP 失锁 / 相机时钟残差过大 → `false`，SLAM 决定是否使用。
- 多传感器融合的成败多半在时间同步，不在算法。

## 8. 当前代码状态（2026-12-05）

**三进程全部落地**（分支 `agents/goal-skill`，每个模块一个提交；构建：`cmake --preset windows` → `cmake --build build --config Release` → `ctest`，11 个测试套件）：

| 模块 | 位置 | 要点 |
|---|---|---|
| 构建 / 依赖 | 根 `CMakeLists.txt`、`vcpkg.json` | 子目录按存在性加入；开关 `PV_WITH_{ZENOH,OPENCV,VIDEO,HIK,GTSAM}`；依赖全部走 vcpkg（zenoh 用 `D:/3rd-lib` 预编译，`PV_ZENOH_ROOT`） |
| `libs/protocol` | `frame_hub.{h,cpp}` | `FramePtr=shared_ptr<const Frame>`；环形 FrameHub（`std::array` 槽 + 每消费者 Cursor，LatestOnly/Sequential） |
| `libs/wire` | `wire.{h,cpp}` | `PvHeader` + POD（TagObservation/Imu/Odometry/Pose/CameraInfo/H264Segment），`encode*/decode*`，JSON 镜像 |
| `libs/platform` | `platform.h`、`device_watcher*`、`yaml_json.h` | 线程名 / unixNowNs；USB 热插拔（Win `CM_Register_Notification`、Linux udev）；yaml-cpp → nlohmann |
| `libs/zenoh_io` | `zenoh_io.{h,cpp}` | pimpl Session/Publisher/Subscriber/Queryable，QoS 预设，matching 订阅者计数，`query()` 支持 payload |
| `libs/video` | `video_encoder.{h,cpp}` | ffmpeg 编码器（qsv/mf/nvenc/x264），Annex-B → NAL 列表；QSV 必须显式 `forced_idr` |
| `camera/hik` | `hik_camera.{hpp,cpp}` | `HikCamera : ICamera`，唯一引用 MVS SDK；`CameraClock` 水印锚点 + 漂移拟合 + 锁存降级 |
| `core/` | `camera/`、`pipeline/`、`pipelines/`、`control/`、`telemetry/`、`discovery/`、`app/` | CameraManager 状态机 + 对账；`IPipeline`/Runner/Registry；Preview（MJPEG/H.264 懒加载 + 叠加层）/ AprilTag（apriltag3/opencv 双后端，IPPE 位姿，协方差）/ Calibration（ChArUco，分箱采图）；ControlThread 命令（含 `calib_*`）；遥测 2 Hz JSON；PTP 监视 |
| `slam/` | `slam_app.*`、`ekf_localizer.*`、`tag_map.*`、`bounded_queue.h` | 内置误差状态 EKF（IMU 传播 + tag 位姿更新 + 里程计速度观测）、TagMap YAML、`pv/ctrl/slam` 命令、地图原子写 |
| `server/` | `config_store.*`、`zenoh_bridge.*`、`http_api.*`、`process_supervisor.*` | 配置唯一写者（校验/原子写/历史）；`/api/v1/*` + `/ws`；router 会话 + `pv/server/config/desired` queryable；预览桥（SPS/PPS 前插、按会话独立投递）；Job Object 子进程监管 |
| `web/` | `index.html`、`style.css`、`app.js` | 纯静态，MJPEG 预览（默认）/ WebCodecs H.264（avcC），四页：相机 / 标定 / 定位 / 配置 |
| `tools/` | `hik_probe`、`zenoh_pub_probe`、`preview_probe`、`tag_synth_pub`、`synthetic_camera` | 真机 / 回环冒烟工具 |

**实测**（Ultra 7 155H，1440×1080@120）：取流 119.8–121 fps；apriltag3 2.0–2.5 ms/帧；QSV 720p30 编码 4.5–5.5 ms/帧；server→core 反拉配置 + 热挂管线闭环；SLAM 合成观测收敛误差 <0.5 mm；浏览器 WebCodecs 出图。

**差距 / v2**：GTSAM 因子图后端（`PV_WITH_GTSAM`，`IEstimator` 接口待抽）、外参在线精修、WS 鉴权、多机 PTP 实测、Radxa Q8B 实测、`core --record` / `slam --replay`。

## 9. 迁移路线（按序；✅ 已完成）

1. ✅ `FramePtr` → `shared_ptr<const Frame>`；环形 `FrameHub`（`std::array` 槽 + 每消费者 Cursor）。
2. ✅ `DeviceRegistry`（`map<sn, DeviceInfo>`）+ `ICamera` + 异常回调重连；相机层不再依赖 Zenoh。
3. ⏳ **负载实测**（`70-capacity.md` §8）：5 台 120 fps 取流、QSV 5 路编码——单机已实测，多机待做。
4. ✅ `IPipeline` + 注册表 + 线程包装；Preview（MJPEG 默认 / H.264 硬编，懒加载）与 AprilTag（`pv/cameras/{sn}/tags`）。
5. ✅ `libs/wire`（裸字节 POD）；`idl/` 源文件按决策 #23 不再需要（手写 POD 即线格式）。
6. ✅ SLAM v1：内置 EKF（决策 #29）；GTSAM 因子图 + 外参在线优化为 v2。
7. ✅ 服务后端：HTTP + YAML 配置 + Zenoh router + 静态前端（设备发现 → 添加相机）。
8. ✅ Calibration（ChArUco 内参）；⏳ PTP 多机验证。

每一步的 PR 拆分与验收标准见 `docs/architecture/60-engineering.md` §8。

## 10. 动手前先做的验证

1. **USB 拓扑**：5 台 1440×1080@120 的 Mono8 流量 0.9 GB/s，确认每控制器 ≤ 2 台（`70-capacity.md` §2）。
2. FrameHub 扇出到 3 条空管线的 CPU / 丢帧 / in-flight 峰值；TSAN。
3. AprilTag 单帧耗时在 155H / Q8B（决定 Q8B 的 `max_fps`）。
4. QSV / MPP 5 路 720p30 并发编码 + WebCodecs 端到端延迟。
5. 双机 PTP 锁定后时间戳偏差；双相机拍同一闪烁源测 offset / drift（`80-time-sync.md` §7）；Q8B 上 AprilTag 单帧耗时（155H 已有实测 3.62/6.86 ms）。
6. `MV_CC_FreeImageBuffer` 在 SDK 回调线程内调用是否安全（决策 #13）。

## 11. 已知坑

- **zenoh-c 共享内存 API 还在 `Z_FEATURE_UNSTABLE_API` 后面**（`D:\3rd-lib\zenoh-c\include\zenoh_commons.h:226`）。稳定前不要把关键路径押在 SHM 上。
- `MV_CC_EnumDevices` **非线程安全**（SDK 头注明多线程枚举会释放/申请列表内存），且返回列表由 SDK 持有 → 只在控制线程调、立刻深拷贝。
- 慢消费者占满 SDK 缓存节点 → 驱动停出图。靠"槽数 < 节点数" + `framesInFlight` 看门狗。
- Windows SDK 的 `interface` 宏与 `zenoh.hxx` 冲突：先包含 `MvCameraControl.h` 再包含 zenoh（`publisher/main.cpp` 已如此）；长期靠 `camera/hik/` 隔离。
- `cv::setNumThreads` 必须显式设置，否则每条管线各自拉满 OpenCV 线程池导致超订。
- `serialize_msg_prefix` 的零拷贝技巧依赖"最后一个成员是空字节序列且位于缓冲末尾"，只对那种消息形状成立；新架构下不再使用。
- CameraInfo 不要和图像同 key 每帧发。
- 海康 `DeviceTimestampIncrement` 可能是 tick 频率（1e8 ticks/s）而不是 ns/tick，u64 乘法 3 小时就溢出；`ns_per_tick` 必须 double（`hikvision-timestamp-sync` skill §1）。
- 时间锚点必须用曝光结束（水印），用曝光开始（`DeviceTimestamp`）做锚点在 AE 下偏移抖动 p95 劣化到 19 ms。
- OpenCV 的 AprilTag 字典与官方打印图相差 180°，两库的标签坐标系也差一个 `diag(1,-1,-1)`；混用库与打印图前先按 `apriltag-detection-pose` skill 验证朝向。
- `#pragma pack` 结构体只用 `memcpy` 访问；ARM 上未对齐访问会崩。
- **预览两个坑**：① server 不能"每 tick 只转发最新一段"——100 ms 轮询会把 30/60 fps 抽成 ≤10 fps，被抽掉的 P 帧让后续帧失去参考，动态拖影到下一个 IDR；必须按 seq 逐段转发，落后时跳**最近**的 IDR。② H.264 的关键帧位是 `0x04`（bit 0 是小端标记）；`h264_qsv` 不设 `forced_idr=1` 时"关键帧"是非 IDR 切片，WebCodecs 永远起不来；WebCodecs `description` 要 avcC 不是 Annex-B（见 `40-server.md` §10.1）。默认 MJPEG 可绕开 ②。
- C++ ranged-for 里 `for (auto &x : obj()["key"])` 会绑定到临时对象的子对象（悬空），先把 json 存到局部变量再遍历。
- **PowerShell 管道给 `python -` 会把中文变成 `?`**：编辑含中文的源文件一律用编辑工具，不要用 here-string 脚本改写。
- Radxa Q8B 上 AprilTag 单核 ~15–22 ms（估算）→ 120 fps 不可能全检，靠 hub 跳帧到 45–65 fps。
- Windows 原生 PTP 支持有限，多机同步前先验证（决策 #21）。

## 12. 决策记录

| # | 日期 | 决策 | 理由 | 状态 |
|---|---|---|---|---|
| 1 | 2026-12-04 | 像素不出进程；Zenoh 只做边界 | 1440×1080@120 mono8 = 179 MB/s/相机，序列化 + 回环是 CPU 与延迟黑洞 | 已定 |
| 2 | 2026-12-04 | SLAM 独立进程（修订：原计划放核心进程线程） | 多传感器输入、地图会话独立、故障隔离 | 已定 |
| 3 | 2026-12-04 | 帧共享所有权 + 每消费者游标（跳帧语义） | ≤3 管线扇出、允许跳帧 | 已定（实现见 #14） |
| 4 | 2026-12-04 | 保留 ROS2 IDL struct，不编译 CDR | 去依赖成本低，IDL 单一来源 | 已定 |
| 5 | 2026-12-04 | 管线编译期注册表 | 单进程多线程下 DLL 收益小 | 已定 |
| 6 | 2026-12-04 | 配置 YAML + 原子写 + 版本号 | 数据量小，已有 yaml-cpp | 已定 |
| 7 | 2026-12-04 | 热路径跨进程用 POD 线格式（`#pragma pack(1)` + `PvHeader`），控制面用 JSON | 零依赖、可抓包、可演进；CDR 只留给将来的 ROS2 桥接进程 | 已定 |
| 8 | 2026-12-04 | ~~FrameHub 槽位支持取流中 `subscribe/unsubscribe`~~ → 被 #14 取代：固定槽环形队列 + 游标，挂载/卸载 = 创建/销毁 Cursor，不需要改槽表 | 标定管线需要按需挂载；快路径无争用 | 已修订 |
| 9 | 2026-12-04 | ~~SLAM v1 用 `EkfLocalizer`~~ → 被 #20 取代：v1 用因子图（GTSAM），EKF 作无 IMU 时的降级 | 用户倾向因子图 | 已修订 |
| 10 | 2026-12-04 | server 用 C++17（httplib + nlohmann + yaml-cpp + zenoh-cpp） | 单一工具链、复用编解码；前端保持静态 SPA | 已定 |
| 11 | 2026-12-04 | 配置唯一写者是 server；core 启动时反拉期望状态 | 消除"谁先启动"的竞争，core 可独立运行 | 已定 |
| 12 | 2026-12-04 | `idl/` 为唯一来源，构建期生成，禁止 `CdrAux` | 当前仓库缺失 IDL，无法重生成 | 已定 |
| 13 | 2026-12-04 | `MV_CC_FreeImageBuffer` 在回调线程调用改为待验证项，失败则引入 `RetireQueue` | 覆盖旧帧时的释放位置未经实测 | 待验证 |
| 14 | 2026-12-04 | FrameHub = `std::array` 固定槽位环形队列，单写多读，槽数 < SDK 节点数 | 缓存友好、无动态分配、hub 不会占满驱动池 | 已定 |
| 15 | 2026-12-04 | 相机以 **序列号为主键**；`EnumDevices` 只在控制线程调用，结果拷进 `map<sn, DeviceInfo>` | SDK 枚举非线程安全且列表内存由 SDK 持有 | 已定 |
| 16 | 2026-12-04 | ~~Preview 改为 H.264 硬编 + Annex-B 直通 Zenoh，WebCodecs 解码~~ → 被 #30 修订：默认 MJPEG，H.264 可选 | 720p60 JPEG 带宽/延迟不可接受；ffmpeg 8 已带 QSV/MF | 已修订 |
| 17 | 2026-12-04 | 外参归 SLAM 在线优化；Calib 管线只管内参（ChArUco） | 相机管线只对相机负责；设计外参 + 在线微调省掉同步抓帧 | 已定 |
| 18 | 2026-12-04 | 热路径 Zenoh 载荷为裸字节；JSON/YAML 仅控制面与前端 | 同一份 IDL，字段键是纯开销 | 已定 |
| 19 | 2026-12-04 | 时间域：PTP 域 0，表示统一 Unix ns，TAI↔UTC 只在驱动边界换算 | 多机协同 + 相机锁存对齐的是 `system_clock` | 已定 |
| 20 | 2026-12-04 | SLAM v1 用因子图最小实现或封装库（GTSAM/Ceres），EKF 作为无 IMU 时的降级 | 用户倾向因子图；多机多传感器下因子图扩展性更好 | 已定（v1 范围由 #29 修订） |
| 29 | 2026-12-04 | SLAM v1 先落地**内置误差状态 EKF**（零依赖：IMU 传播 + tag 位姿更新 + 里程计速度观测），因子图（GTSAM）作为 v2 可选后端 | 用户决定渐进式实现；EKF 已端到端跑通 tags→pose，先交付可用链路 | 已定 |
| 21 | 2026-12-04 | Windows 上的 PTP 客户端方案（Intel 网卡 PTP / Meinberg / 其他） | 多机协同一半机器是 Windows；原生支持有限 | **待验证** |
| 22 | 2026-12-04 | server 默认 bind `0.0.0.0:8080`、无 token；Zenoh router 模式 | 用户决定；局域网部署，与 PhotonVision 行为一致 | 已定 |
| 23 | 2026-12-04 | 热路径用手写 POD（`libs/wire`），fastddsgen 生成 struct 只作字段参考、ROS2 桥接时才需要 | 生成的 struct 含 `std::string/vector`，不可 `memcpy`、不可 `static_assert` | 已定 |
| 24 | 2026-12-04 | Preview 带宽/编码：≤720p 保长宽比、H.264 硬编（QSV/MF/RKMP/x264 回退）、GOP 30、每帧一段 Annex-B | 低延迟 + 订阅者快速进入 | 已定 |
| 25 | 2026-12-04 | Calib 管线复用 Preview 编码器（`InjectOverlay`），不自己开编码器 | 硬编会话稀缺；标定画面带角点叠加 | 已定 |
| 26 | 2026-12-04 | 相机时钟：**水印锚点（曝光结束）+ offset-vs-time 漂移拟合**为主路径，锁存法降级 | `hikvision-timestamp-sync` 实测：水印锚点 p95 0.12–0.17 ms，曝光开始锚点 AE 下 19 ms，锁存法 p50 0.75–1.5 ms；漂移 ≈220 ms/天 | 已定（修订 §7 原锁存法描述） |
| 27 | 2026-12-04 | AprilTag 预算采用 155H 实测：全链路 3.62 ms p50 / 6.86 ms p99（dec=3，3 标签） | `apriltag-detection-pose` skill §5；5×120 fps 在 155H 上 CPU 宽裕，瓶颈是 USB 拓扑 | 已定 |
| 28 | 2026-12-04 | Q8B 数字标注为估算（无实测），A76 ≈ 4–6× 155H P-core | 尚无 Radxa 实机数据 | 待验证 |
| 30 | 2026-12-05 | **Preview 默认改为 MJPEG**（core 内 `cv::imencode`，`encoding: h264` 仍需显式开启）；WS 帧加 1 字节 `mode`；server 预览投递改为 5 ms 轮询 + 每会话 seq 游标 | 原 100 ms 轮询每 tick 只发"最新一段"，把 60 fps 抽成 10 fps 且丢掉 P 帧 → 卡顿 + 动态鬼影。MJPEG 每帧独立，从根上不存在参考链问题 | 已定 |

## 13. 如何更新本文

- 改了进程划分 / 所有权模型 / 契约表 / 消息策略 → 改对应章节 + 决策记录追加一行（不改历史行）。
- 新增或改名 Zenoh key → 同步第 5 节表格。
- 新发现的坑 → 第 11 节，一句话 + 位置。
- "当前代码状态"在第 8 节，随里程碑更新。
