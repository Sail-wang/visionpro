# 60 · 工程横切：线程、错误、日志、测试、构建

## 1. 线程模型汇总

| 进程 | 线程 | 优先级 | 允许阻塞 | 备注 |
|---|---|---|---|---|
| core | 主线程 | normal | 是 | 只做生命周期，1 Hz tick |
| core | 控制线程 | above normal | 是 | 唯一修改相机/管线状态的地方 |
| core | SDK 回调（每相机） | highest | **否** | 只做 `hub->publish()`；任何阻塞都会停流 |
| core | 管线线程（每管线） | above normal | 是 | 编码/检测 |
| core | 时钟线程（1 个管全部相机） | normal | 是 | 周期锁存，错开 100 ms |
| core | 遥测线程 | below normal | 是 | 1–2 Hz JSON |
| core | 健康线程 | normal | 是 | 500 ms 巡检 |
| slam | 求解线程 | above normal | 否（有时间预算） | 每次 `step(10ms)` |
| slam | 适配回调（zenoh） | normal | 否 | 反序列化 + 入队 |
| slam | 输出线程 | normal | 是 | 发布位姿 |
| server | HTTP 线程池 | normal | 是 | 4–8 线程 |
| server | 监督线程 | normal | 是 | 1 Hz 检查存活 |

线程命名统一 `pv-core:left/apriltag` 形式（Windows `SetThreadDescription`，Linux `pthread_setname_np`），抓 dump 时直接可读。

Windows 上在 `main` 开始处调用一次 `timeBeginPeriod(1)`，退出时 `timeEndPeriod(1)`：否则 `sleep_for(1ms)` 实际可能是 15.6 ms，会直接毁掉 1 ms 轮询类的逻辑。

## 2. 错误处理

```cpp
struct Status {
    int code = 0;                 // 0 = 成功；负数沿用 MVS 错误码风格；正数为自定义
    std::string message;

    bool ok() const { return code == 0; }
    static Status ok() { return {}; }
    static Status error(int c, std::string m) { return {c, std::move(m)}; }
};
```

约定：

- **跨模块返回 `Status`，不抛异常**。异常只允许出现在启动阶段（配置解析、库初始化）。
- 热路径（`onFrame`、`publish`）内部 `try/catch(...)` 兜底并计数，绝不让异常穿过线程边界。
- 错误码要能定位：`0x` 十六进制进日志，人可读的消息进状态。
- 所有"可恢复失败"（相机打不开、标定失败）都必须有明确的下一步（重试 / 退避 / 需人工）。

## 3. 日志与观测

- **spdlog**（vcpkg 可用）：控制台 + 按天轮转文件，`logs/<process>-<date>.log`，保留 7 天。
- 分类 logger：`camera.left`、`pipeline.left.tags`、`slam.estimator`、`server.http`。
- 结构化字段：`log->info("frame_drop camera={} count={}", id, n)`，不要拼字符串。
- 频率限制：同一 key 的重复错误 1 秒最多一条（`spdlog::flush_on` + 自定义 `rate_limited` 助手）。
- **事件环**：每进程内存里保留最近 64 条 `{t, level, kind, subject, detail}`，通过状态快照/`/logs/events` 暴露。这是"用户看到异常 → 我们定位"的最短路径。
- 不要把每帧都打日志；`--verbose` 才开 trace。

## 4. 测试

### 4.1 分层

| 层 | 位置 | 内容 |
|---|---|---|
| 单元 | `tests/unit/` | FrameHub 语义、BoundedQueue、ClockModel、wire 编解码、配置校验/迁移 |
| 集成 | `tests/integration/` | 合成相机 → core（无硬件）；Zenoh 回环；POD 跨进程 |
| 回放 | `tests/replay/` | 录制的观测流喂 SLAM，逐位比对 |
| 基准 | `tests/bench/` | hub 扇出、H.264 编码（QSV/MPP/x264）、tag 检测（155H / Q8B）、因子图优化 |

### 4.2 合成相机（必须做）

`tools/synthetic_camera`：实现 `ICamera`，按配置的分辨率/帧率生成图案（棋盘、随机噪声、从目录读 PGM 循环播放），时间戳用真实 `system_clock`。

价值：CI 无硬件也能跑通 core → pipeline → SLAM 全链路；性能测试可复现。这一项投入 1 天，回报极高。

### 4.3 录制与回放

```
core --record <dir>       # 写 frames.idx（FrameMeta）+ 观测流 observations.pvr
core --replay <dir>       # 不取流，按时间轴喂管线
slam --replay <dir>       # 只读观测流
```

录制默认只存 FrameMeta + 抽帧图像（每 N 帧一张 JPEG），不存全部原始帧，避免几十 GB。观测流必须全量。

### 4.4 关键用例

1. 扇出 3 消费者、其中一个故意卡 3 s：其余两个 fps 不掉，卡的那个 `overwritten` 增长。
2. 相机 `stop()` 时仍有在途帧：`waitFramesIdle` 成功后才 `CloseDevice`。
3. 相机拔出：5 s 内进 `Degraded` → `NotFound`，插回后自动恢复 `Streaming`。
4. 配置非法（fps 超范围、管线数 4）：拒绝写入并保留旧配置。
5. `TagObservation` 追加字段后旧 reader 仍能解析。
6. 进程被 `TerminateProcess` 杀掉：server 在 30 s 内拉起。

## 5. 构建

### 5.1 CMake 目标

```
photonvision_protocol   (STATIC)  libs/protocol
photonvision_wire       (STATIC)  libs/wire
photonvision_idl        (INTERFACE) 生成头（仅 ROS2 桥接需要，可延后）
photonvision_zenoh_io   (STATIC)  libs/zenoh_io（含订阅者计数、QoS 预设）
photonvision_video      (STATIC)  libs/video（libavcodec 封装：qsv / mf / rkmpp / x264）
photonvision_hik        (STATIC)  camera/hik（**唯一**包含 MVS 头/库的目标）
photonvision_core       (EXE)    core/
photonvision_slam       (EXE)    slam/
photonvision_server     (EXE)    server/
synthetic_camera        (EXE)    tools/（另有 hik_probe / zenoh_pub_probe / preview_probe / tag_synth_pub）
```

传输宏：`photonvision_hik` 用 `PRIVATE` 链接 MVS；`zenoh_io` 用 `PRIVATE` 链接 zenohcxx，头文件**不导出** zenoh 类型（pimpl）；`video` 用 `PRIVATE` 链接 libavcodec。这样上层编译单元不会碰到 `interface` 宏冲突或 ffmpeg 的宏污染。

### 5.2 跨平台（Windows x86-64 / Linux x86-64 / Linux ARM64）

| 项 | Windows | Linux | 备注 |
|---|---|---|---|
| 编译器 | MSVC 19.3x（VS2022） | GCC 13+ / Clang 17+ | 两者都要 `/W4` / `-Wall -Wextra` 干净 |
| 第三方 | vcpkg | vcpkg 或系统包（apt） | OpenCV、Eigen、GTSAM、nlohmann、yaml-cpp、spdlog、httplib 两边一致 |
| zenoh-c / zenoh-cpp | `D:/3rd-lib` 预编译 | 源码构建（zenoh-c 是 Rust，需 cargo）或 apt | ARM 上必须自编译 |
| ffmpeg | **vcpkg `ffmpeg` 已在 `vcpkg.json`（features: gpl, x264, openssl, qsv）**；WinGet ffmpeg 8 仅作命令行验证（含 h264_qsv/h264_mf） | apt `libavcodec-dev`（Ubuntu 自带 qsv/vaapi），或 vcpkg 同一套 | Radxa 需自编译带 `--enable-rkmpp` 的 ffmpeg |
| MVS SDK | `C:/Program Files (x86)/MVS/Development` | `/opt/MVS` | API 相同，路径不同 |
| 线程命名 | `SetThreadDescription` | `pthread_setname_np` | 封装 `pv::ThisThread::SetName` |
| 热插拔 | `CM_Register_Notification` | libudev | 封装 `IDeviceWatcher` |
| 进程监管 | Job Object | `prctl(PR_SET_PDEATHSIG)` + systemd 可选 | 封装 `ProcessSupervisor` |
| 定时精度 | `timeBeginPeriod(1)` | 默认够 | |
| PTP | Intel 网卡 PTP 驱动 / Meinberg（待验证） | `linuxptp`（ptp4l + phc2sys） | 见 `80-time-sync.md` |

所有平台相关代码集中在 `libs/platform/`（≤ 10 个头文件），业务代码不出现 `#ifdef _WIN32`。

### 5.3 编译选项

MSVC：`/W4 /permissive- /utf-8 /Zc:preprocessor /MP`；Release `/O2 /Ob3`。
GCC/Clang：`-Wall -Wextra -Wpedantic`；Release `-O3 -march=native`（x86）/ `-O3 -mcpu=cortex-a76`（ARM，Q8B 的 A76 + A55 big.LITTLE 时用 `-mcpu=generic` 并靠线程亲和性）。
**`/fp:fast` 只给视觉热路径的目标**（`core/pipelines/*`、`libs/video`）；SLAM 数值代码必须 `/fp:precise`（MSVC）/ 默认（GCC）。
`#pragma pack` 结构体只用 `memcpy` 访问，ARM 上不对齐访问会崩。

### 5.4 构建加速

Windows 上默认是单进程构建：`cmake --build` 不传 `/m`，CMake Tools 的 `cmake.parallelJobs` 默认 0 也不会传 `-j`。当前配置：

- **并行**：MSVC 加 `/MP`（工程内多源文件并行）；`windows-base` 构建预设带 `nativeToolOptions: ["/m"]`（工程间并行，MSBuild 用满所有节点）。
- **不做无谓的重扫**：`VCPKG_APPLOCAL_DEPS=OFF`。vcpkg 的 applocal 步骤每次构建都重新扫描依赖（本机实测约 17 s/次），改由 `copy_runtime_dlls()` 用 `$<TARGET_RUNTIME_DLLS>` 精确复制，未变化时 `copy_if_different` 几乎零成本。
- **编译器缓存**：`PV_USE_COMPILER_CACHE`（默认 ON）自动查找 `sccache`/`ccache` 并设置 `CMAKE_<LANG>_COMPILER_LAUNCHER`；MSVC 下同时把调试信息改为 `/Z7`（内嵌），让 Debug/RelWithDebInfo 也能命中。**VS 生成器不实现 launcher**（CMake 仅 Makefile/Ninja 支持），所以 Windows 上要对象缓存得换 Ninja 生成器；`linux` 预设本来就是 Ninja，直接生效。
- vcpkg 依赖走二进制缓存，已装好的包不会重编。

本机实测（22 逻辑核，Release）：全量构建 270 s → 73 s，无改动空转构建 63 s → 7 s。

### 5.5 预设与 IDE

`CMakePresets.json`：`windows`（VS2022 + vcpkg）/ `linux`（Ninja + vcpkg）配置预设，配 `windows-release` / `windows-debug` / `linux-release` 构建与测试预设。CI 矩阵：Windows + Linux x64 构建 + 单元测试；ARM64 构建只做编译检查（Q8B 实机测）。

vcpkg 由 `cmake/vcpkg-toolchain.cmake` 定位：优先读 `VCPKG_ROOT` 环境变量，未设置时回退到本机常见路径（`D:/3rd-lib/vcpkg`、`C:/vcpkg`），所以预设不依赖启动 IDE 时的 shell 环境。VS Code 的 CMake Tools 首次打开工作区时要在状态栏选一次配置预设（`windows`），之后按工作区记住；构建会同时执行 `deploy_to_execute`，若 `execute/` 里的 exe 正在运行，Windows 会锁文件导致复制失败，先停进程再构建。

## 6. 部署

```
execute/                              (Windows)  /  opt/photonvision/  (Linux)
  photonvision-core
  photonvision-slam
  photonvision-server
  web/                                 # 静态前端（server --web-root）
  config/photonvision.yaml            # 由 server 生成/更新
  config/field/tags.yaml
  config/history/
  web/index.html ...                  # 静态 SPA
  logs/
  [Windows] zenohc.dll  yaml-cpp.dll  opencv_world4120.dll  MvCameraControl.dll  avcodec*.dll ...
  [Linux]   依赖走系统 .so，MVS 在 /opt/MVS
```

- `deploy_to_execute` 只把 exe 复制到 `execute/`；运行期 DLL 仍在 vcpkg（`vcpkg_installed/x64-windows/bin`）与 zenoh-c（`D:/3rd-lib/zenoh-c/bin`，或 `PV_ZENOH_ROOT`）的 bin 目录，靠启动脚本加 PATH / LD_LIBRARY_PATH。
- 启动：`run.ps1` / `run.sh` 只起 server（server 自己拉 core/slam），并预置上述 DLL 搜索路径与 `--config` / `--web-root` 的绝对路径。server 默认 `--listen 0.0.0.0:8080`，Zenoh router `tcp/0.0.0.0:7447`。
- 开机自启：Windows 计划任务 / 服务；Linux systemd unit（`After=network-online.target`，PTP 就绪后再起 core）。
- Radxa：用 sdcard 镜像 + 预编译 deb，`apt install` 部署；ffmpeg/MPP 依赖单独打包。

## 7. 编码约定

- `#pragma once`；头文件里不 `using namespace`。
- 命名空间：`pv`（协议）、`pv::core`、`pv::slam`、`pv::server`、`pv::hik`。
- 类型 `PascalCase`，函数/方法 `camelCase`，成员 `snake_case_`，常量 `kPascalCase`（沿用现有代码风格）。
- 头文件包含顺序：对应头 → C 标准库 → C++ 标准库 → 第三方 → 本项目。
- 每个非平凡类写清楚：线程归属（哪个线程调用）、生命周期、不变量。现有 `hikcamare.hpp` 的注释风格就是标杆。
- 不用裸 `new/delete`、不用裸 `mutex.lock()`。

## 8. 第一批落地任务（按 PR 拆分）

| # | 任务 | 文件 | 验收 | 状态 |
|---|---|---|---|---|
| 1 | 把 `publisher/protocol` 提升为 `libs/protocol`，`FramePtr` 改 `shared_ptr`，实现 **环形 FrameHub**（`std::array` 槽 + Cursor） | `libs/protocol/*` | 单元测试覆盖 6 条不变量（见 10-vision-core §6.5）；TSAN 干净 | ✅（TSAN 待 Linux） |
| 1b | **负载实测探针**（不依赖新架构）：5 台 120 fps 取流 + 单台 AprilTag 计时 + QSV/MPP 5 路编码 | `tools/*` | 得到 `70-capacity.md` §8 的基线数字 | ⏳ 155H 单机已测 |
| 2 | `camera/hik/` 落地：`ICamera` + `DeviceRegistry` + 异常回调重连，适配现有分层 RAII | `camera/hik/*`、`core/discovery/*` | 合成相机与真机都能跑；拔插 5 s 内恢复；无 zenoh 依赖 | ✅ |
| 3 | `core/app` 骨架：配置拉取、控制线程、状态快照、发现事件 | `core/app/*` | 无相机启动不崩；Zenoh 断开可恢复 | ✅ |
| 4 | `libs/video` + Preview 管线（H.264 硬编，懒加载） | `libs/video/*`、`core/pipelines/preview/*` | WebCodecs 端到端 < 100 ms；无订阅者时 CPU 为 0 | ✅（延迟待量化） |
| 5 | `libs/wire`（裸字节 POD；IDL 生成按决策 #23 不做） | `libs/wire/*` | 布局 `static_assert` 通过；x86/ARM 字节一致 | ✅ |
| 6 | AprilTag 管线（发布到 `pv/cameras/{sn}/tags`） | `core/pipelines/apriltag/*` | 独立订阅者能解析 `TagObservationArray` | ✅ |
| 6b | Calibration 管线（ChArUco 内参，分箱采图，叠加层走 Preview） | `core/pipelines/calibration/*` | 合成板回收 fx 误差 <3%，RMS <0.5 px | ✅ |
| 7 | SLAM v1：内置 EKF（IMU 传播 + tag 更新）+ 订阅 / 发布 / 控制面；v2 GTSAM 因子图 | `slam/*` | 合成观测收敛到真值；地图持久化 | ✅ v1（GTSAM v2） |
| 8 | server + 静态前端（设备发现页 → 添加相机 → 改配置热下发） | `server/*`、`web/` | 发现未配置相机 → 页面添加 → 下发生效 | ✅ |

## 9. 风险清单

| 风险 | 影响 | 缓解 |
|---|---|---|
| USB 控制器拓扑不够（5 台 179 MB/s） | 取流断流，软件无解 | **先查硬件**；每控制器 ≤ 2 台；GigE 需 2.5G+ |
| Radxa Q8B 的 AprilTag 单核 ~15–22 ms（估算，无实测） | 120 fps 全检不可能 | hub 跳帧到 45–65 fps；v2 RGA + RKNN |
| GTSAM 在 Windows / ARM 构建困难 | SLAM 延期 | 备选 Ceres；`IBackend` 隔离 |
| Windows PTP 客户端不成熟 | 多机时间同步 | 待验证（决策 #21）；Intel 网卡 PTP / Meinberg；退而求其次 NTP（精度 ~1 ms，只够 tag 不够 IMU） |
| `MV_CC_FreeImageBuffer` 在 SDK 回调线程调用不安全 | FrameHub 覆盖旧帧时可能死锁 | 先写探针测试；必要时改 `RetireQueue` |
| zenoh-c 版本 API 差异（advanced publisher / SHM / 订阅者通告） | 编译或行为不一致 | 只用稳定 API；封装在 `libs/zenoh_io`；订阅者检测有控制消息回退 |
| MPP/QSV 并发会话驱动内存 | 5 路编码 OOM | 实测；必要时预览降到 2 路 |
| 海康 SDK 反复 open/close 挂设备 | 无法恢复 | 500 ms 冷却 + 退避 |
| 旧 `msg/` 生成物与 `idl/` 不一致 | 字段错位 | ✅ 已删除生成物；v1 手写 POD，无 IDL 生成（决策 #23） |
| `#pragma pack` 结构体在 ARM 上对齐问题 | 崩溃或数据错位 | 只用 `memcpy` 访问；`static_assert(sizeof)`；CI 跑 ARM |
