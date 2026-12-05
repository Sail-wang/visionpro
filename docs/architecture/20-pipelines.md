# 20 · 管线框架与具体管线

## 1. 框架

### 1.1 接口

```cpp
namespace pv::core {

struct PipelineSettings {          // 来自配置，已通过 JSON schema 校验
    std::string type;              // "preview" / "apriltag" / "calibration"
    std::string name;              // 同相机内唯一，用于日志与状态
    nlohmann::json config;         // 各管线自定义
};

struct PipelineStats {
    uint64_t frames = 0;           // 实际处理的帧数
    uint64_t skipped = 0;          // 因落后而跳过的帧数（来自 hub Cursor）
    uint64_t errors = 0;
    double   fps = 0;              // EMA
    double   latency_ms = 0;       // onFrame 耗时 EMA
};

enum class PipelineState { Unloaded, Configured, Running, Faulted };   // 懒加载管线用 Unloaded

// 管线拿到的全部外部能力，通过接口注入，不直接依赖 zenoh / 相机 SDK
struct PipelineContext {
    std::string serial;            // 相机序列号（主键，用于 topic key）
    std::string alias;
    std::shared_ptr<const CameraIntrinsics> intrinsics;   // 标定后更新（原子替换）
    std::function<void(std::string key, const uint8_t* data, size_t size, PublishQos)> publish;
    std::function<void(std::string key, Bytes&& data, PublishQos)> publishMove;   // 大块（H.264）
    std::function<void(std::string key, const nlohmann::json&)> publishJson;      // 给前端的镜像
    Logger& log;
    std::atomic<bool>* shutdown;
};

class IPipeline {
public:
    virtual ~IPipeline() = default;
    virtual Status configure(const PipelineSettings&, PipelineContext&) = 0;   // 只在未运行时调用
    virtual void   onFrame(const Frame&) = 0;       // 只读借用；不得保存 Frame 引用
    virtual void   flush() {}                       // 停止时调用（收尾、发最后一帧）
    virtual PipelineStats stats() const = 0;
};

using PipelineFactory = std::function<std::unique_ptr<IPipeline>()>;

class PipelineRegistry {
public:
    static PipelineRegistry& instance();
    void add(std::string type, PipelineFactory);
    std::unique_ptr<IPipeline> create(const std::string& type) const;
};

#define PV_REGISTER_PIPELINE(TypeName, Class)                                  \
    static const bool g_reg_##Class = [] {                                     \
        PipelineRegistry::instance().add(TypeName, [] { return std::make_unique<Class>(); }); \
        return true; }();
}
```

### 1.2 Runner

```cpp
class PipelineRunner {           // 一个实例 = 一个线程 + 一个 hub Cursor
public:
    bool start(FrameHub& hub, std::shared_ptr<IPipeline> p, Cursor::Mode mode);
    void stop();                 // 置位 → notify → join
    PipelineState state() const;
};
```

- `onFrame` 抛异常 → 捕获、`++errors`、继续；连续 100 次 → 停该管线（`Faulted`），相机不受影响。
- 管线线程名 `pv-core:<alias>/<name>`（Windows `SetThreadDescription`，Linux `pthread_setname_np`）。
- `cv::setNumThreads(1)` 在进程启动时设置一次：管线并行度由"每管线一线程"提供，不让 OpenCV 内部再开池（避免 5 台相机 × 3 管线超订）。

### 1.3 运行时开销最小化

- `configure()` 里一次算好并缓存：目标 `cv::Size`、缩放插值方式、ROI、LUT、编码器句柄、topic key 字符串（`std::string` 拼接只在 configure 发生）。
- `onFrame()` 里：**零堆分配**（复用成员 `cv::Mat` / `std::vector`）、**零字符串比较**（分支条件在 configure 时变成 `bool` 成员或 `std::variant` 的类型）、**零配置查询**。
- 能用 `constexpr` 的（缓冲上限、GOP 长度、缩放阈值）写成 `constexpr`；管线类型在注册表里是编译期可知的字符串字面量，运行期只查一次。
- 需要不同算法路径（例如"是否需要去马赛克"）用 `std::variant` 或模板静态分发，而不是每帧 `if (encoding == ...)` 字符串比较——`PixelEncoding` 是 `enum class`，比较本身是整数，可以保留；字符串只在 configure 时解析一次。

### 1.4 配置与热更新

- 管线的 `configure` 只在**未运行**时调用；配置变更 = `stop → 重新 create/configure → start`。
- 不允许运行中改 `type`；改 `name` 视为删除 + 新建。
- 每条管线自己解析 `config`，非法值返回 `Status` 错误，整台相机的对账失败并保留旧配置。

## 2. Preview 管线：MJPEG（默认）/ H.264，懒加载

### 2.1 定位（回答"preview 的定位很奇怪"）

Preview **不是"看图工具"**，它是：

1. **UI 的视频源**：前端所有相机画面都来自这条管线；
2. **标定/调试的辅助通道**：标定管线不自己发布视频，而是**复用 preview 的话题**把带叠加层的画面发出去（见 §4.6）；
3. **可卸载**：没有订阅者时它完全不占 CPU、不占 hub 槽、不占编码器。

因此它是**唯一允许在无订阅者时自动卸载**的管线。AprilTag 管线永远常驻（SLAM 需要它），标定管线按需激活。

### 2.2 规格与设计

| 项 | 决定 |
|---|---|
| 输出分辨率 | ≤ 720p（长边 1280），**保持长宽比**：1440×1080 → 1280×960（4:3）；按相机实际宽高比缩放 |
| 帧率 | 目标 30–60 fps，默认 30；由 `fps` 配置，限速在 `onFrame` 入口 |
| 编码 | `encoding: mjpeg`（默认）→ OpenCV `imencode` JPEG（`quality` 默认 80），每帧独立，丢帧不花屏。`encoding: h264` → 优先硬件：Intel 155H → `h264_qsv`；Windows 备选 `h264_mf`；Radxa Q8B → `h264_rkmpp`；全部不可用 → `libx264 -preset ultrafast -tune zerolatency` |
| 封装 | mjpeg：`JpegFrame`（PvHeader + JPEG 字节），一帧一个 Zenoh 消息；h264：Annex-B 裸流、每帧一段，IDR 段带 SPS/PPS |
| GOP | 仅 h264 有意义；固定 30 帧（0.5 s @60），订阅者从最近的 IDR 开始 |
| 延迟 | 编码器 `low-latency`：`bframes=0`、`lookahead=0`、slice 单片；实测 mjpeg 5–8 ms/帧、h264_qsv ~5–6 ms/帧（960×720） |
| 带宽 | 720p30：MJPEG q80 ≈ 11–13 Mbit/s / 相机；H.264 ≈ 4–8 Mbit/s / 相机 |
| QoS | `congestion=DROP`，`priority=RealTime`；MJPEG 丢帧无副作用，H.264 丢帧必须等下一个 IDR |
| 懒加载 | 订阅者数 0 → 卸载；≥ 1 → 挂载。去抖 1 s |

### 2.3 编码器抽象

```cpp
class IVideoEncoder {
public:
    virtual ~IVideoEncoder() = default;
    virtual Status open(int width, int height, int fps, int bitrate_kbps, CodecPrefs) = 0;
    // 输入 I420（或 NV12，取决于硬编要求），输出 0..n 个完整 NAL 单元（Annex-B）
    virtual Status encode(const cv::Mat& frame, bool force_keyframe,
                          std::vector<std::vector<uint8_t>>& nalus_out) = 0;
    virtual void flush(std::vector<std::vector<uint8_t>>& nalus_out) = 0;
    virtual std::string backendName() const = 0;    // "qsv" / "mf" / "rkmpp" / "x264"
};

std::unique_ptr<IVideoEncoder> MakeEncoder(const std::vector<std::string>& preferred);
```

实现 `FfmpegEncoder`（libavcodec，按 `preferred` 顺序尝试 `avcodec_find_encoder_by_name`），首选顺序由配置给：x86 默认 `["h264_qsv","h264_mf","libx264"]`，ARM 默认 `["h264_rkmpp","libx264"]`。`vcpkg.json` 已声明 `ffmpeg`（features: `qsv`, `x264`, `gpl`），`libs/video` 直接链 vcpkg 的 libavcodec；本机 ffmpeg 8.0.1（WinGet）仅用于命令行验证编码器存在（含 `h264_qsv / h264_mf / h264_nvenc / libx264`）。

**像素格式**：QSV 要求 NV12；Bayer → `cvtColor` 到 BGR → 缩放 → `cvtColor` 到 YUV420P/NV12，三步都在管线线程。若实测色彩转换成为瓶颈，加一步"直接 Bayer → YUV"的 OpenCV 路径（`cvtColor(BayerRG2YUV_I420)` 存在）。

### 2.4 懒加载实现

```
PipelineContext 注入 subscriberCount(key) 函数（来自 zenoh_io 的 publisher 通告统计）
PreviewPipeline 每 500 ms 检查：
    subscribers == 0 持续 1 s → 返回 kRequestUnload（Runner 把它 stop 并从 hub 退订，状态 Unloaded）
CameraManager 对账时：
    desired 含 preview 管线 → 若 Unloaded 且 subscribers > 0 → 重新 configure + start
    （对账每秒跑一次；订阅者事件到达时也投递 TriggerReconcile，延迟 < 200 ms）
```

订阅者检测：Zenoh publisher 在声明时会收到 `Z_EVENT_SUBSCRIBER` 通告（zenoh-c 的 `z_publisher_get` / listener），`libs/zenoh_io` 把它封装成 `std::atomic<int> subscriber_count`。如果当前 zenoh 版本不提供，回退到"server 定期发 `preview_want {sn, on}` 控制消息"。

### 2.5 前端如何消费

- **MJPEG（默认）**：`createImageBitmap(new Blob([jpeg], {type:'image/jpeg'}))` → `drawImage`。每帧独立，上一帧没画完就丢，不会花屏；开销主要在上传纹理（960×720 约 1–2 ms）。
- **H.264（测试项）**：WebCodecs `VideoDecoder`（Chrome/Edge 94+）：收 Annex-B NAL，先喂 SPS/PPS 配置（`configure({codec:"avc1.640028"})`），再逐帧 `decode()`。必须从 IDR 开始、不得缺帧，否则拖影到下一个 IDR。
- WS 帧里用 1 字节 `mode` 区分两种载荷（0=H264Segment，1=JpegFrame），详见 `40-server.md` §6。

## 3. AprilTag 管线

**目标**：输出 SLAM 前端语义的观测，带精确时间戳与协方差，发布到**带相机序列号的话题**。

### 3.1 检测后端

| 后端 | 优点 | 缺点 | 建议 |
|---|---|---|---|
| AprilTag 3 C 库 | 有 `decision_margin` / `hamming`，精度与速度最好 | 需引入第三方源码 | **默认** |
| OpenCV `cv::aruco`（4.7+ 支持 AprilTag 家族） | 无额外依赖，已在用 OpenCV | 无 decision margin | 备用/对比 |

两者用同一个 `ITagDetector` 接口隔离，配置切换，便于 A/B：

```cpp
struct TagDetection {
    int32_t id;
    float corners[8];        // TL, TR, BR, BL，(u,v) 像素
    float decision_margin;   // 无则填 NAN
    int32_t hamming;
};

class ITagDetector {
public:
    virtual void detect(const cv::Mat& gray, std::vector<TagDetection>& out) = 0;
};
```

### 3.2 处理流程

```
Frame(只读)
  ├─ 若不是 mono8：Bayer→gray / BGR→gray（在管线线程内做）
  ├─ detect → TagDetection[]
  ├─ solvePnP（IPPE_SQUARE，使用内参 + tag_size_m）
  ├─ 计算协方差（见 3.3）
  └─ 打包 TagObservationArray（POD）→ publish("pv/cameras/{sn}/tags")
```

### 3.3 位姿与协方差

- 角点顺序固定 TL→TR→BR→BL，3D 模型点 `(±s/2, ±s/2, 0)`，`s = tag_size_m`。
- 位姿解算：官方库的正交迭代 **10 次**（实测 0.19 ms/标签，与 50 次迭代结果等价）；OpenCV 备选 `SOLVEPNP_IPPE_SQUARE`（0.11 ms）。多解取重投影最小，并**用 `err2/err1 > 0.2` 丢弃平面二义性解**。
- 协方差：`Σ = σ_px² · (JᵀJ)⁻¹`，`σ_px` 取重投影 RMS 与配置下限的较大者。
- 输出位姿是**相机光学系**（官方 AprilTag 约定：x 右、y 上、z 朝前 → 与 OpenCV 光学系差 `diag(1,-1,-1)`，管线内部统一转成 OpenCV 光学系后再发布，SLAM 不需要知道用的哪个库）；外参由 SLAM 处理（见 30-slam.md §6）。

### 3.4 输出格式

发布到 `pv/cameras/{sn}/tags`，**每帧一条**（即便 0 个 tag 也发，让 SLAM 知道"这帧看过了但没有"）：

```cpp
#pragma pack(push, 1)
struct TagObservation {
    int32_t tag_id;
    uint8_t family;          // 0=36h11, 1=25h9, 2=16h5
    uint8_t reserved[3];
    float   corners[8];
    float   t[3];            // 相机系平移（米）
    float   q[4];            // x,y,z,w
    float   covariance[36];  // 6x6 行优先
    float   decision_margin;
    float   reprojection_px;
};                           // 220 B
struct TagObservationArray {
    PvHeader header;         // magic/version/kind/seq/flags
    int64_t  stamp_ns;       // 采集时刻（PTP 域 Unix ns）
    char     serial[32];     // 相机序列号
    uint32_t count;
    uint32_t elem_size;      // sizeof(TagObservation)
    uint8_t  clock_valid;
    uint8_t  pad[3];
    // TagObservation[count]
};
#pragma pack(pop)
```

带宽：每帧固定 64 B 头 + 220 B × tag 数；120 fps × 平均 4 tag ≈ 110 kB/s / 相机。

### 3.5 配置

```yaml
- type: apriltag
  name: tags
  config:
    family: tag36h11
    tag_size_m: 0.1651
    detector: apriltag3          # apriltag3 | opencv_aruco
    max_hamming: 0
    min_decision_margin: 30
    max_reprojection_px: 2.0
    covariance_floor_px: 0.5
    tag_ids_allowlist: []        # 空 = 不限
    publish_empty: true          # 无 tag 的帧也发
```

### 3.6 性能（155H 实测，来源 `apriltag-detection-pose` skill §5）

1440×1080、t=4、3 个标签：

| 步骤 | p50 | p99 |
|---|---|---|
| BayerRG8→GRAY（1.56 MP） | 0.47 ms | 0.90 ms |
| 检测 dec=3 | **2.59 ms** | 4.53 ms |
| 位姿 3 标签（正交迭代 10 次） | 0.56 ms | 1.43 ms |
| **全链路** | **3.62 ms ≈ 276 fps** | **6.86 ms ≈ 146 fps** |

- **120 fps 单相机有余量**（p99 146 fps）；dec=2 则 p99 146→≈ 221 fps 检测-only，但检测 p50 翻倍。
- `nthreads` 2→4→6 **无差别**（四边形检测串行）：管线线程 `cv::setNumThreads(1)` 不会牺牲检测速度。
- 位姿解算用 AprilTag 自带正交迭代 10 次（0.19 ms/标签），不要用 `estimate_tag_pose`（内部 50 次迭代 + 双解，慢 5 倍）。
- 门控：`hamming > 0` 丢弃；`err2/err1 > 0.2`（平面二义性）丢弃；`decision_margin` 低于阈值丢弃。
- 多相机在 155H 上：3 相机 dec=3 贴着 100 fps（p99），5 相机需 dec=4 或 ROI 跟踪快通道（t=2, dec=2, 1.32 ms）。
- **Radxa Q8B 无实测**，按 A76 单核约为 155H P-core 的 4–6 倍估算（检测 ~10–16 ms），见 `70-capacity.md` §4。
- 坐标系：OpenCV 的 AprilTag 字典与官方打印图差 180°，且 `R_apriltag = R_cv × diag(1,-1,-1)`；统一用官方库 + 本文档约定的 TL→TR→BR→BL，不要混用。

## 4. Calibration 管线（只管内参）

### 4.1 原则

- **相机管线只对相机负责**：输出**内参**（焦距、主点、畸变、`width/height`）。
- **外参（相机→机体）不在 core 做**：由设计值给定、SLAM 在线优化（见 `30-slam.md` §6）。
- 标定板用 **ChArUco**（棋盘 + ArUco），比纯棋盘好：部分遮挡也能检测、每格有唯一 id、姿态估计更稳。
- 参考 ROS2 `camera_calibration` 包的交互（自动采图、进度反馈、覆盖度提示）。

### 4.2 状态机

```
Unloaded ──calib_start──► Warmup(丢弃 10 帧) ──► Capturing ──样本满足──► Solving ──► Result
                                                  │   ▲                     │
                                                  │   └──── 不满足 ────────┘
                                                  └── cancel ──► Unloaded
```

### 4.3 采图条件（自动）

每帧检测 ChArUco 角点，满足**全部**条件才收：

| 条件 | 默认 | 目的 |
|---|---|---|
| 板完整在画面内（所有角点距边界 > 20 px） | 是 | 边缘畸变大 |
| 清晰度：Laplacian 方差 > 阈值（按分辨率归一化） | 可配 | 防运动模糊 |
| 与上一个样本间隔 ≥ 300 ms | 是 | 避免连续重复帧 |
| **姿态分箱**：把板的 `(俯仰, 偏航)` 分成 5×5 网格，每箱最多 2 张 | 是 | 覆盖度 |
| **位置分箱**：板中心在画面 3×3 网格，每箱最多 4 张 | 是 | 覆盖边缘 |

- 最多 40 张；最少 12 张（棋盘）/ 15 张（ChArUco）才允许求解。
- **自动求解触发**：达到上限，或已收 ≥ 最少张数且覆盖度（姿态箱 + 位置箱已填数）≥ `stall_bins`（默认 12）后连续 `stall_s`（默认 2 s）没有新样本。
- 只保存**角点坐标**（`std::vector<cv::Point2f>` + 对应 3D 点），不保存图像。
- 进度上报（JSON 到 server）：`{"frames": 23, "pose_bins": "12/25 filled", "pos_bins": "7/9", "missing": ["tilt<-30,yaw>30", "top-left"]}`——前端据此画热力图，告诉用户"把板移到左上角、倾斜一些"。

### 4.4 求解后端（选精度最好的）

| 后端 | 说明 | 选择 |
|---|---|---|
| `cv::calibrateCamera`（`pinhole_radtan`：k1,k2,p1,p2，`CALIB_FIX_K3`） | OpenCV，快 | 默认（v1，`solver: opencv_pinhole_radtan`） |
| **`basalt` / `Kalibr` 风格**（Ceres，全逆向投影模型） | 精度更高，支持 pinhole-radtan / fov / ds | 可选，v2 |
| `anipose` / `libcbdetect` | 不适用 | — |

v1 用 OpenCV（`pinhole_radtan` + `CALIB_FIX_K3`），输出 RMS 重投影；RMS > 阈值（默认 0.5 px）→ 回 `Capturing` 并提示。v2 接 Ceres 后端做全逆向投影（接口 `ICalibSolver` 隔离）。

**多模型选择**：对同一组数据同时拟合 `pinhole-radtan(k1,k2,p1,p2)` 与 `pinhole-fov`，比较验证集重投影，自动选更好的，并在结果里记录所选模型。

### 4.5 结果

```yaml
camera_info:
  serial: DA1234567
  width: 1440
  height: 1080
  model: pinhole_radtan
  fx: 1123.4  fy: 1123.9  cx: 719.1  cy: 539.7
  dist: [k1, k2, p1, p2]
  rms_reprojection_px: 0.21
  samples: 36
  solver: opencv_pinhole_radtan
```

- 通过 `calib_start` 的 query 响应返回 server（**server 写配置，core 不写**）。
- core 收到 server 回填的 CameraInfo 后，原子替换 `PipelineContext.intrinsics`，AprilTag 管线下一帧即用新内参。
- 重发 `pv/cameras/{sn}/info`。
- **控制命令**（`pv/ctrl/core` query，`{sn, pipeline?: "calib"}`）：`calib_start` → Warmup；`calib_cancel` → Idle；三者都返回当前状态 JSON（`state / frames / min_frames / max_frames / pose_bins / pos_bins / rms_px / message / camera_info`）。管线需先出现在 desired 里（`type: calibration`），未挂载时命令返回失败。

### 4.6 标定画面走 Preview 话题

标定管线**不自己开编码器**（硬件编码器是稀缺资源，QSV/MPP 并发会话有限）。做法：

```
Calibration 管线检测到角点 → 把角点叠加层（线段 + 圆圈 + 分箱提示色）画到一张缩放后的图上
  → 放进 PreviewPipeline::InjectOverlay(sn, jpeg_or_mat)
Preview 管线下一帧编码前把 overlay 合成上去（alpha 混合，只在 preview 分辨率）
```

这样：
- 标定期间用户在 UI 里看到的就是 preview 流 + 实时角点 + 分箱热区提示；
- 编码器只有一个；
- 标定结束，`InjectOverlay` 清空，preview 恢复干净画面。

如果 preview 处于 `Unloaded`（没人看），标定启动时**强制挂载 preview**（server 打开标定页时会订阅 preview，自然触发）。

## 5. 管线健康与状态

| 指标 | 告警条件 | 处理 |
|---|---|---|
| `fps` | < 配置帧率 50% 持续 5 s | `Degraded` + 事件 |
| `latency_ms` | > 帧间隔 80% 持续 5 s | 事件；考虑降分辨率或跳帧 |
| `skipped` 增速 | > 帧率 50% | 消费端跟不上（AprilTag 在 Radxa 上会触发） |
| `errors` | 递增 | > 100 次/分钟 → `Faulted` |
| `preview.state` | `Unloaded` 超过 60 s 且 server 在线 | 提示 server 没有订阅（可能是配置错误） |
