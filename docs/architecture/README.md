# photonvision+ 模块架构（细化）

本目录是 [system-architecture skill](../../.github/skills/system-architecture/SKILL.md) 的展开：skill 给全局约束和契约总表，这里给每个模块的内部结构、接口、线程与失败处理。

| 文档 | 内容 |
|---|---|
| [10-vision-core.md](./10-vision-core.md) | 视觉核心进程：启动与编排、相机层、FrameHub、时钟、遥测 |
| [20-pipelines.md](./20-pipelines.md) | 管线框架与三条具体管线（Preview / AprilTag / Calibration） |
| [30-slam.md](./30-slam.md) | SLAM 进程：输入适配、队列、时间模型、估计器、地图 |
| [40-server.md](./40-server.md) | 服务后端：HTTP API、配置存储、进程编排、预览转发 |
| [50-messages.md](./50-messages.md) | `idl/`（ROS2 上游下载）与代码生成、POD 裸字节线格式、Zenoh QoS 映射 |
| [60-engineering.md](./60-engineering.md) | 线程总表、错误处理、日志、测试、跨平台构建与部署、落地任务 |
| [70-capacity.md](./70-capacity.md) | **负载预算**：5×1440×1080@120 在 Ultra 7 155H / Radxa Q8B 上的带宽、内存、CPU、编码器可行性 |
| [80-time-sync.md](./80-time-sync.md) | **PTP 时间域**：gPTP 域选择、TAI/UTC 表示、各平台锁定状态、`clock_valid` 判定 |

## 系统级前提

- 多机协同，**PTP（gPTP，域 0）硬件时间同步**；所有时间戳 Unix ns（UTC）。
- 最高负载 **5 台 1440×1080@120 fps** 相机（mono8 ≈ 0.9 GB/s 总像素流量）。
- 目标硬件 **Radxa Q8B（ARM）** 与 **Intel Ultra 7 155H（x86）**；软件平台 **Windows + Linux**。
- 相机以**序列号为主键**；Zenoh 载荷为**裸字节**；前端为**静态页面**，局域网直连无 token。

## 目标目录结构

```
<repo>/
  idl/
    upstream/               # 从 ros2/common_interfaces 下载的 .idl（固定 commit，保留许可头）
    pv_msgs/msg/*.idl       # 自建消息（TagObservation 等）
  libs/
    protocol/               # pv::Frame / FrameMeta / PixelLease / FrameHub（进程内，无依赖）
    wire/                   # 裸字节 POD 编解码 + JSON 镜像
    zenoh_io/               # Session / Publisher / Queryable 的 RAII 封装 + 订阅者计数 + QoS 预设
    video/                  # IVideoEncoder（ffmpeg/libavcodec：qsv / mf / rkmpp / x264）
  core/                     # photonvision-core
    app/  discovery/  control/  camera/  frame/  pipeline/  pipelines/  telemetry/
  slam/                     # photonvision-slam（因子图）
    app/  input/  time/  estimator/  map/  output/
  server/                   # photonvision-server
    http/  config/  orchestration/  zenoh_client/  web/（静态 SPA 构建产物）
  camera/hik/               # 海康驱动实现（只有此处依赖 MVS SDK）
  viewer/                   # 调试工具（订阅 H.264 预览）
  config/                   # 运行期配置、场地图、历史
  execute/                  # 部署输出
```

规则：**MVS SDK 只允许被 `camera/hik/` 引用**；**zenoh 头只允许被 `libs/zenoh_io/` 和各进程的 `app/` 引用**（管线代码不直接碰 zenoh，用 `PipelineContext` 注入的发布接口）；**ffmpeg/libavcodec 只允许被 `libs/video/` 引用**。

### 现状 → 目标的迁移映射（合并 `ring-buffer-pipeline` 后）

| 现在（已合并） | 目标 | 动作 |
|---|---|---|
| `publisher/camera/hikcamare.{hpp,cpp}` | `camera/hik/` | 移动 + 改名 `HikCamera` 实现 `ICamera`；`PublisherFactory` 已删，sink 已是 `FrameSink` |
| `publisher/protocol/protocol.h` | `libs/protocol/` | 移动；`FramePtr` → `shared_ptr` |
| `publisher/protocol/frame_ring.{h,cpp}` | `libs/protocol/frame_hub.{h,cpp}` | 替换为环形 FrameHub + Cursor |
| `publisher/main.cpp` | `tools/synthetic_camera` + `core/app` | 其 CLI 基准逻辑迁到 `tests/bench/` |
| `publisher/CMakeLists.txt` | `camera/hik/CMakeLists.txt` | 已只链 MVS + 标准库，拆分成本低 |
| `msg/`（fastddsgen 生成物） | 删除，改为 `idl/upstream` + 构建期生成 | 见 `50-messages.md` |
| `viewer/`（CDR + OpenCV 显示） | 订阅 H.264 的调试工具 | 重写 |
| `vcpkg.json` 的 `ffmpeg[gpl,x264,openssl,qsv]` | `libs/video` | 直接复用 |

## 进程与线程总表

| 进程 | 常驻线程 | 说明 |
|---|---|---|
| core | 1 主线程 | 生命周期 / 对账循环 |
| core | 1 控制线程 | 处理所有 Zenoh 命令，串行改状态；**唯一调用 `EnumDevices` 的线程** |
| core | 1 发现监听线程 | 热插拔事件（Windows `CM_Register_Notification` / Linux udev）或 1–2 Hz 轮询；只投递 `TriggerEnum` |
| core | 每相机 1 个 SDK 回调线程 | **厂商拥有**，只做 FrameHub publish + 异常回调投递 |
| core | 每管线 1 个线程 | 阻塞只影响自己；preview 无订阅者时卸载 |
| core | 1 个时钟线程 | 周期锁存标定 + 漂移拟合，管全部相机；读 PTP 状态 |
| core | 1 遥测线程 | 1–2 Hz 状态快照 |
| core | 1 健康监控线程 | 看门狗、重连退避 |
| slam | 1 主 + 1 求解线程 + N 适配回调（zenoh 线程）+ 1 输出线程 | |
| server | 1 HTTP 线程池 + 1 Zenoh 回调 + 1 监督线程 | |

线程预算上限：`相机数 × (1 + 管线数) + 7`（主线程、控制、发现、时钟、遥测、健康、Zenoh）。管线数按 3 计；5 台相机约 27 线程，详见 `70-capacity.md` §7。超过 8 台相机时把 `PipelineRunner` 换成固定线程池（接口已预留 `IExecutor`）。

## 里程碑

| 里程碑 | 交付 | 验收 |
|---|---|---|
| M0 | `libs/protocol` + FrameHub（环形队列）+ 合成相机源 | 扇出 3 消费者、10 分钟零泄漏、in-flight 不超预算、TSAN 干净 |
| M0.5 | **负载实测**（`70-capacity.md` §8 的 6 项） | 155H / Q8B 的取流、编码、检测基线数字 |
| M1 | core：设备注册表 + 相机层 + 重连 + Preview（H.264 懒加载） | 浏览器 WebCodecs 看到 720p30；拔插相机 5 s 内恢复 |
| M2 | core：AprilTag 管线 + `libs/wire` | 观测消息可被独立订阅者解析；Q8B 上确认 45–65 fps 跳帧（实测替换估算） |
| M3 | slam 骨架（GTSAM 固定滞后） | 单相机 tag 输入 → 位姿输出，重启相机不丢图 |
| M4 | server + 静态前端 | 发现未配置相机 → 页面添加 → 下发生效；进程崩溃自动拉起 |
| M5 | Calibration（ChArUco 内参）+ SLAM 外参精修 | 内参 RMS < 0.5 px；外参扰动 2 cm/1° 收敛 |
| M6 | PTP 多机验证（`80-time-sync.md` §7） | 两机时间戳偏差 < 100 µs；失锁 5 s 内 `clock_valid=false` |
