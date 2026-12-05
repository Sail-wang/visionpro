# 50 · 消息层与线格式

## 1. 原则（用户决定）

1. **Zenoh 载荷 = 裸字节**。收发双方编译同一份 struct，直接 `memcpy`，**没有字段键、没有文本**。
2. **IDL 来源 = ROS2 上游**。`sensor_msgs`、`geometry_msgs`、`nav_msgs`、`builtin_interfaces` 直接从 [ros2/common_interfaces](https://github.com/ros2/common_interfaces) 下载（Apache-2.0），不手抄；自建 `pv_msgs` 用同样风格手写。
3. **JSON/YAML 只给前端和人看**：控制面、状态、配置。每个热路径 topic 可以有一个低频 JSON 镜像（可选），不作为主路径。
4. **不用 CDR**。生成物只要 struct 头文件。

## 2. 目录

> **v1 实现状态（2026-12-05）**：按决策 #23，热路径直接用 `libs/wire` 手写 POD（`#pragma pack(1)` + `static_assert`），**没有 `idl/` 目录，也没有 fastddsgen 步骤**。下面的 IDL / 生成章节是"将来接 ROS2 桥接时"的方案，保留作设计参考。`pv_msgs/TagObservation` 等的字段定义以 `libs/wire/wire.h` 为准（§5）。

```
idl/
  README.md                  # 来源 commit、许可、下载脚本
  upstream/                  # 从 common_interfaces 拷贝（保留许可头）
    builtin_interfaces/msg/Time.idl
    std_msgs/msg/Header.idl
    sensor_msgs/msg/{Image,CameraInfo,RegionOfInterest,Imu,PointCloud2,CompressedImage}.idl
    nav_msgs/msg/Odometry.idl
    geometry_msgs/msg/{Pose,PoseWithCovariance,PoseWithCovarianceStamped,Quaternion,Vector3,TransformStamped}.idl
  pv_msgs/
    msg/TagObservation.idl
    msg/TagObservationArray.idl
    msg/CameraStatus.idl
    msg/SlamStatus.idl
tools/fetch_idl.ps1 / .sh    # 用 git sparse-checkout 或 raw URL 拉取，固定 commit
```

**现状**：仓库 `msg/` 里只有 fastddsgen 生成物，**没有 `.idl`**。第一个任务就是补 `idl/upstream`（见 §3）并删除生成物。

## 3. 代码生成

```cmake
find_program(FASTDDSGEN fastddsgen REQUIRED)
set(IDL_GEN_DIR "${CMAKE_BINARY_DIR}/generated/idl")

file(GLOB_RECURSE IDL_FILES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/idl/*.idl")
foreach(idl ${IDL_FILES})
    add_custom_command(OUTPUT ... COMMAND ${FASTDDSGEN} -d ${IDL_GEN_DIR}/upstream -I "${CMAKE_SOURCE_DIR}/idl/upstream" ${idl} ...)
endforeach()

add_library(photonvision_idl INTERFACE)
target_include_directories(photonvision_idl INTERFACE "${IDL_GEN_DIR}")
```

- 生成物**不得**含 `*CdrAux*`、`.ipp`、`*PubSubTypes*`；CMake 加校验步骤，发现即 `FATAL_ERROR`（fastddsgen 不同版本的 `-cdr`/`-typeobject` 开关语义有变，所以用结果校验而不是依赖开关）。
- `photonvision_idl` 只提供 include 路径，不链 fastcdr。

## 4. 线格式：两类

| 用途 | 格式 | 例 |
|---|---|---|
| **热路径小消息** | `#pragma pack(1)` POD，定宽字段，统一 `PvHeader` | tags、imu、odom、pose、camera_info |
| **大块流** | `PvHeader` + 原始字节 | H.264 段、JPEG 帧 |
| 控制面 | JSON（nlohmann） | 配置、命令、状态、发现事件、地图 |

### 4.1 热路径 POD：直接用生成的 struct 还是手写 POD？

**结论：热路径用手写 POD（`libs/wire`），生成 struct 只作为"字段定义的参考"。**

原因：
- fastddsgen 的 struct 含 `std::string`、`std::vector`、`eProsima_user_DllExport`，**不是 trivially-copyable**，不能 `memcpy`，也不能 `static_assert(sizeof)`。
- 手写 POD 可以 `static_assert(sizeof(T) == N)` 固定布局，ARM/x86 都安全。
- IDL → POD 的映射是机械的（`string` → `char[N]`，`sequence<T>` → 变长尾部 + `count`），`libs/wire` 里手写并注释对应 IDL 字段。

非热路径（配置、状态）用 JSON，也不需要生成 struct。所以**生成 struct 实际用得很少**——保留 IDL 作为"单一来源文档"，生成步骤可以延后到真的需要 ROS2 桥接时再做。

### 4.2 POD 规则（硬性）

1. 只允许定宽类型：`int8/16/32/64_t`、`uint*_t`、`float`、`double`、`char[N]`。
2. 禁止 `std::string`、`std::vector`、指针、虚函数、引用成员。
3. `static_assert(std::is_trivially_copyable_v<T>)` + `static_assert(sizeof(T) == N)`。
4. 小端序（x86 / ARM 默认都是小端）；`PvHeader.flags.bit0` 标记。
5. 结构体只**追加**字段，不删除、不改类型、不改顺序；变长数组消息带 `elem_size`。

### 4.3 统一头部

```cpp
#pragma pack(push, 1)
struct PvHeader {
    char     magic[4];         // "PVM1"
    uint8_t  version;          // 线格式版本，当前 1
    uint8_t  kind;             // 1=tags 2=imu 3=odom 4=pose 5=camera_info 6=h264 7=jpeg
    uint8_t  flags;            // bit0: little_endian(=1), bit1: crc32 存在, bit2: keyframe(h264)
    uint8_t  reserved;
    uint32_t payload_len;      // 头部之后字节数（不含 crc）
    uint64_t seq;              // 发送方单调递增
};
#pragma pack(pop)
static_assert(sizeof(PvHeader) == 20);
```

CRC32 默认**关闭**（Zenoh TCP 自带校验；多机链路若走 UDP 多播再开）。

### 4.4 `TagObservationArray`

```cpp
#pragma pack(push, 1)
struct TagObservation {
    int32_t tag_id;
    uint8_t family;            // 0=36h11 1=25h9 2=16h5
    uint8_t reserved[3];
    float   corners[8];        // TL,TR,BR,BL 的 (u,v)
    float   t[3];              // 相机系平移 (m)
    float   q[4];              // x,y,z,w
    float   covariance[36];    // 6x6 行优先
    float   decision_margin;
    float   reprojection_px;
};                             // 220 B
struct TagObservationArray {
    PvHeader header;
    int64_t  stamp_ns;         // PTP 域 Unix ns
    char     serial[32];       // 相机序列号（主键）
    uint32_t count;
    uint32_t elem_size;        // sizeof(TagObservation)
    uint8_t  clock_valid;
    uint8_t  pad[3];
    // TagObservation[count]
};
#pragma pack(pop)
static_assert(sizeof(TagObservation) == 220);
static_assert(sizeof(TagObservationArray) - sizeof(PvHeader) == 56);
```

### 4.5 H.264 段

```cpp
struct H264Segment {
    PvHeader header;           // kind=6, flags.bit2 = 是否以 IDR 开头
    int64_t  stamp_ns;         // 该段首帧采集时刻
    char     serial[32];
    uint16_t width, height, fps;
    uint16_t nal_count;
    // uint32_t nal_sizes[nal_count]
    // uint8_t  data[]
};
```

一段 = 一个 GOP 内从 IDR 到下一个 IDR 前的所有帧？**不是**——为了低延迟，**每帧一段**（ IDR 帧 + 后续 P 帧各自一段），订阅者从任意 IDR 段开始解码。GOP 30 帧，所以最坏等 0.5 s 出图。

**注意**：H.264 段的参考链必须完整。转发端（server）只能按 `seq` 连续投递；一旦缺口就跳到最近的 IDR，绝不能送"参考帧没送过"的 delta。

### 4.6 JPEG 帧（MJPEG 预览，默认）

```cpp
struct JpegFrame {
    PvHeader header;           // kind=7，flags.bit2 恒为 1（每帧独立可解）
    int64_t  stamp_ns;
    uint16_t width, height;
    uint32_t data_size;
    // uint8_t data[data_size] // 原始 JPEG
};
```

发布到 `pv/cameras/{sn}/preview`（与 H.264 同一话题，由 `PvHeader.kind` 区分）。每帧独立，订阅端可以直接丢弃落后帧。

## 5. 编解码层 `libs/wire`

```cpp
namespace pv::wire {
template <typename T> std::vector<uint8_t> encode(uint8_t kind, uint64_t seq, const T& msg);
template <typename T> bool decode(const uint8_t*, size_t, T& out, std::string* err);

// 变长
std::vector<uint8_t> encode(const TagObservationArray& hdr, const TagObservation* items, uint32_t n);
bool decode(const uint8_t*, size_t, TagObservationArray& hdr, std::vector<TagObservation>&, std::string* err);

// JSON 镜像（低频，可选）
nlohmann::json to_json(const TagObservationArray&, const std::vector<TagObservation>&);
}
```

- 解码用 `memcpy` 到局部对象（不 `reinterpret_cast` 未对齐指针）。
- `decode` 校验 magic / version / payload_len / elem_size / count × elem_size 不越界。

## 6. Zenoh QoS 映射（与 skill §1.1 对应）

| 数据 | congestion | priority | history | 订阅端处理 |
|---|---|---|---|---|
| 预览段（H.264/JPEG） | DROP | Real Time | Last | 入环形历史（120 段），WS 按 seq 游标取走 |
| tags | DROP | Data | Last | 解码 + 入 BoundedQueue(16) |
| imu / odom | BLOCK | Data | Last | 解码 + 入 BoundedQueue(4096/512) |
| pose | BLOCK | Data | Last | 解码 + 入队 |
| 状态 / 发现 | DROP | Data Low | Last | 直接更新 StateCache |
| 命令 / 配置 | query（可靠） | — | — | 串行执行 |

zenoh-cpp 设置位置：`Session::PublisherOptions::{congestion_control, priority}`；订阅端 `Session::SubscriberOptions` + 回调里不阻塞。

**BLOCK 的风险**：发布端在订阅端慢时会阻塞。core 发布 tags 用 DROP 所以无风险；IMU 驱动用 BLOCK 时，驱动进程必须能承受背压（它自己的发送线程阻塞，不丢数据）。SLAM 端 IMU 队列满时的策略是"丢最旧 + 告警"，而不是阻塞 zenoh 回调。

## 7. 与 ROS2 的关系

- 本项目进程间不走 DDS。需要接 ROS2 机器人时加独立桥接进程，桥接里才链 fastcdr + 生成的 `CdrAux`。
- 桥接的两端：Zenoh POD ↔ CDR。因为 IDL 同源，字段一一对应。

## 8. 测试

| 测试 | 方法 |
|---|---|
| 布局稳定性 | 每个 POD `static_assert(sizeof == N)` + 字段偏移 |
| 往返 | 随机 → 编码 → 解码 → 逐字段比较 |
| 金标准字节 | 存一份十六进制，防误改 |
| 健壮性 | 截断、magic 错、version 高、payload_len 溢出、count 巨大 → 拒绝且不越界 |
| 跨平台 | x86 写文件 → ARM 读（CI 矩阵），逐字节一致 |
| 升级兼容 | 追加字段后旧 reader 仍能解析（`elem_size`） |
