# 10 · 视觉核心进程 `photonvision-core`

> 职责：管相机、出帧、跑管线。**不**做 Web、**不**存配置、**不**跑 SLAM。
> 硬规则：原始像素永不离开本进程；**相机以序列号为主键**。

## 1. 分层

```
app/        Bootstrap · 配置应用 · 主循环 · 信号
control/    Zenoh 命令入口（只入队） · ControlThread（唯一改状态、唯一调 EnumDevices） · 对账
discovery/  DeviceRegistry（map<sn, DeviceInfo>）· 热插拔监听 · 发现事件发布
telemetry/  状态快照 · 健康监控 · 看门狗
camera/     CameraManager · CameraRuntime · ICamera（接口）
pipeline/   IPipeline · PipelineRegistry · PipelineRunner · PipelineContext
pipelines/  preview/ apriltag/ calibration/
frame/      FrameHub（依赖 libs/protocol）
```

依赖方向只能向下：`app → control/discovery/telemetry → camera/pipeline → frame`。
`pipelines/` 不包含 zenoh 头文件，发布能力由 `PipelineContext` 注入。

## 2. 启动顺序

1. 解析命令行（`--config <path>`、`--zenoh-config <path>`、`--standalone`）。
2. 打开 Zenoh session（失败则重试 3 次后进入 standalone 模式：不连后端，只取流）。
3. 打开 MVS 运行时；首次枚举（失败不致命）。
4. 拉取期望状态：query `pv/server/config/desired`（超时 2 s）→ 失败则读本地缓存 `config/cache/last_desired.yaml`。
5. 按期望状态对账（见 §5）。
6. 起控制线程、发现监听、遥测线程、健康线程，进入主循环。

退出顺序严格反向：停控制 → 停管线 → 停取流（等在途帧归还）→ 关设备 → 关 session。每个相机先 `stop()` 再 `close()`，现有 `Grabber::detach()` 的回调退出确认逻辑必须保留。

## 3. 设备注册表 `DeviceRegistry`

### 3.1 为什么需要

- `MV_CC_EnumDevices` 返回的 `MV_CC_DEVICE_INFO_LIST` 内存**由 SDK 内部持有**，且 SDK 头注明：多线程枚举会释放/重新申请列表内存。因此：
  1. **枚举只能在控制线程调用**（唯一调用者）；
  2. 枚举结果**立刻深拷贝**到我们自己的 POD，之后不再引用 SDK 内存。

### 3.2 结构

```cpp
namespace pv::core {

struct DeviceInfo {              // 自有 POD，从 MV_CC_DEVICE_INFO 深拷贝
    std::string serial;          // 主键
    std::string vendor = "hik";
    std::string model;
    std::string user_defined_name;   // 相机里的 UserDefinedName，仅作显示别名
    std::string transport;            // "usb3" | "gige"
    std::string address;              // usb: 总线/端口号；gige: IP
    uint64_t   first_seen_ns = 0;
    uint64_t   last_seen_ns = 0;
    bool       present = false;       // 最近一次枚举是否出现
};

class DeviceRegistry {
public:
    // 只在控制线程调用。遍历枚举结果，diff 出 added / removed，返回事件列表
    std::vector<DiscoveryEvent> update(const MV_CC_DEVICE_INFO_LIST& list, uint64_t now_ns);

    std::optional<DeviceInfo> find(const std::string& sn) const;   // 无锁快照读
    std::vector<DeviceInfo> all() const;

private:
    std::shared_mutex mtx_;
    std::unordered_map<std::string, DeviceInfo> by_serial_;
};

enum class DiscoveryKind { Added, Removed, Reconnected };
struct DiscoveryEvent { DiscoveryKind kind; DeviceInfo info; };
}
```

- `by_serial_` 的 value 是 `DeviceInfo`（含 `std::string`），不是 SDK 指针，所以 map 可以被任意线程以 `shared_lock` 读取。
- `removed` 的设备**不从 map 删除**（保留 `last_seen_ns`），这样"重连"事件能带历史，也避免反复插拔导致 map 抖动。
- 内存：每条 < 1 KB，上限几十台，忽略。

### 3.3 新相机发现

| 平台 | 首选 | 回退 |
|---|---|---|
| Windows | `CM_Register_Notification`（cfgmgr32，无需窗口）过滤 USB 相机设备接口 GUID | `WM_DEVICECHANGE`（需要消息窗口） |
| Linux | `udev` netlink（`libudev`，过滤 `subsystem==usb`，vendor id 海康 `2bdf`） | — |
| 两者 | — | **1–2 Hz 轮询** `EnumDevices`（成本可接受，用户已确认） |

实现为 `IDeviceWatcher` 接口，两种平台实现 + 轮询实现，运行时按可用性选择。监听线程收到事件只做一件事：**向控制线程投递 `TriggerEnum`**。真正的枚举与 diff 永远在控制线程。

发现新 SN 后：

```
registry.update() → event Added
  → 发布 pv/discovery {event:"added", sn, vendor, model, transport, name_alias}
  → 若 SN 已在 desired 配置里 → 直接走 reconcile 打开（这是"已注册相机重新打开"的主路径）
  → 若未配置 → 只上报，等待用户在 server 页面绑定 id / 管线
```

去抖：USB 枚举在插入后可能在 1 s 内多次到达（设备重新枚举），`Added` 事件按 SN 去抖 500 ms。

## 4. 相机层

### 4.1 接口

```cpp
enum class CameraState { Disabled, NotFound, Opening, Configured, Streaming, Degraded, Reconnecting, Faulted };

struct CameraDescriptor {
    std::string serial;      // 主键
    std::string alias;       // 用户可见名（可改）
    std::string vendor;      // "hik"
    std::string model;
    std::string transport;
};

struct CameraSettings {      // 可全量下发，也可只改其中几项
    std::optional<std::string> pixel_format;
    std::optional<uint32_t>    width, height;
    std::optional<double>      fps;
    std::optional<double>      exposure_us;
    std::optional<double>      gain_db;
};

struct CameraCapabilities {
    std::vector<std::string> pixel_formats;
    std::vector<std::pair<uint32_t,uint32_t>> resolutions;   // 离散档位（海康按 SensorMode）
    double fps_max = 0;
    bool exposure_live = false;
    bool gain_live = false;
    double exposure_min_us = 0, exposure_max_us = 0;
};

class ICamera {                 // 只有 camera/hik/ 实现它
public:
    virtual ~ICamera() = default;
    virtual const CameraDescriptor& descriptor() const = 0;
    virtual CameraCapabilities capabilities() const = 0;

    virtual Status open(const DeviceInfo&, const CameraSettings&) = 0;  // 幂等；重新 open = 重配
    virtual Status applyLive(const CameraSettings&) = 0;                // 只含 *_live 为 true 的项
    virtual Status start(FrameSink& sink) = 0;                          // 注册 sink 并取流
    virtual Status stop() = 0;                                           // 等在途帧归还再停
    virtual void   close() = 0;                                          // 幂等

    // 断线通知：实现层在 SDK 异常回调里调用 onDisconnect(sn)；不得阻塞
    using DisconnectHandler = std::function<void(const std::string& sn)>;
    virtual void setDisconnectHandler(DisconnectHandler) = 0;

    virtual ClockInfo clock() const = 0;
    virtual CameraStats stats() const = 0;
};
}
```

驱动注册表：`map<string, function<unique_ptr<ICamera>(const DeviceInfo&)>>`，海康注册为 `"hik"`。

### 4.2 与现有代码的映射

| 现有（`publisher/camera/hikcamare.{hpp,cpp}`，合并后） | 去向 |
|---|---|
| `hikcamare::MvsRuntime` / `DeviceList` | `MvsRuntime` 原样保留；`DeviceList` 退化为"控制线程内的一次性枚举句柄"，结果进 `DeviceRegistry` |
| `hikcamare::DeviceSession` | 保留（含 `holdFrame/releaseFrame/waitFramesIdle`），新增 `registerExceptionCallback` |
| `hikcamare::Grabber` | 保留；handler 已经是"交付 `pv::FrameSink`"，sink 从 `FrameRing` 换成 `FrameHub` 即可 |
| `hikcamare::HikCamare` | 改名 `HikCamera`，实现 `ICamera`。**`PublisherFactory` 已删除**（`activate` 现在收 `shared_ptr<pv::FrameSink>` + `Options{buffers}`），无需再动 |
| `ResolveNsPerTick()` | 保留（double，uptime 比值法）；进 `CameraClock` |
| `TimestampState` | **整体替换**为 §7 的 `CameraClock`（水印锚点 + 漂移拟合） |
| `HikCamare::Options::buffers` | 改为按缓冲预算计算（§6.4），不再是固定 8 |
| `publisher/protocol/protocol.h` 的 `FramePtr = unique_ptr` | 改为 `shared_ptr<const Frame>`（§2） |
| `publisher/protocol/frame_ring.{h,cpp}` | 替换为环形 `FrameHub`（§6）；其 `--slots >= --buffers` 会停流的实测结论是 §6.4 不变量的证据 |

## 5. CameraManager、状态机与重连

### 5.1 状态机

```
Disabled ──enable──► NotFound ──present──► Opening ──ok──► Configured ──start──► Streaming
                        ▲                   │fail                      │                │ 断线
                        │                   ▼                         │                ▼
                        │               Degraded ◄──── 5 次失败 ──────┤          Reconnecting
                        │                   │                          │                │
                        │                   └── 重连成功 ◄─────────────┴────────────────┘
                        │                   │
                        │               Faulted ──reset_camera──► Opening
```

| 状态 | 含义 | 允许的迁移 |
|---|---|---|
| `Disabled` | desired 里 `enabled=false` | enable → NotFound |
| `NotFound` | 注册表里没有此 SN | present → Opening；USB 事件/轮询触发 |
| `Opening` | 正在 Create/Open/配置 | ok → Configured；fail → Degraded |
| `Configured` | 已打开未取流 | start → Streaming；断线 → Reconnecting |
| `Streaming` | 取流中 | 断线 → Reconnecting；错误累计 → Degraded |
| `Degraded` | 可恢复错误（打开失败、取流错误） | 重试 → Opening；5 次失败 → Faulted |
| `Reconnecting` | 收到断线事件，正在重连 | 成功 → Configured → Streaming；超时 → Degraded |
| `Faulted` | 需人工 | `reset_camera` → Opening |

### 5.2 对账（幂等）

```
reconcile(desired):
  for 每个 desired 相机（按 SN）:
      if 不在 registry → state=NotFound，等发现事件；不做其他事
      if 不存在 runtime → 创建 runtime，state=Opening，open(info, settings)
          成功 → Configured；若 desired.enabled → start(sink=hub) → Streaming
      if settings 变了 → 全部字段都是 live 可改 → applyLive；否则 stop → close → open → start（generation++）
      if pipelines 变了 → stop 受影响管线 → unsubscribe → 重建 → subscribe → start
      if enabled 与实际不符 → start / stop
  for 已存在但不在 desired 的相机 → stop → close → 销毁（不销毁 registry 条目）
  发布状态快照
```

所有状态变更只在 **ControlThread** 上执行；Zenoh 回调、SDK 异常回调、热插拔监听都只投递事件。

### 5.3 断线重连流程（参考 `MVS/Samples/C++/General/ReconnectDemo`，改为事件驱动）

demo 的做法：在 `MV_CC_RegisterExceptionCallBack` 回调里，收到 `MV_EXCEPTION_DEV_DISCONNECT` 后 `Close()`，然后 `while(1)` 重新 `EnumDevices` 按 SN 找到后 `Open()` + 重新注册回调 + 恢复 `StartGrabbing()`。**我们不照搬"回调里死循环"**，改为：

```
SDK 异常线程:  onDisconnect(sn)  →  投递事件 Disconnect{sn}  →  立即返回（不阻塞 SDK 线程）
ControlThread: 收到 Disconnect{sn}
    runtime.state = Reconnecting
    stop pipelines（flush）→ hub.clear() → camera.stop()（尽力，可能已失败）→ camera.close()
    记录 reconnect_attempts = 0
    进入重连子状态：每 tick（200 ms 起，退避到 2 s）
        registry.update(EnumDevices())        // 唯一的枚举调用点
        if sn present:
            open(info) → 成功: 注册异常回调 → Configured → 若 desired.enabled: start → Streaming
                          → 发布 Discovery{Reconnected, sn} → 退出子状态
            失败: attempts++ ; attempts >= 5 → Faulted
        else: 等待下一 tick
```

要点：
- **重连前必须重新枚举并重新取 `MV_CC_DEVICE_INFO`**（USB 重插后总线信息会变，旧 info 可能失效）——这是 demo 的关键，保留。
- `close()` 时若 SDK 句柄已失效，`MV_CC_CloseDevice` 可能返回错误，忽略并继续 `DestroyHandle`。
- 冷却：同一 SN 两次 `open` 间隔 ≥ 500 ms（demo 用 `Sleep(100)` 循环，我们放慢一点，避免 SDK 挂死）。
- 断线时 hub 里的帧仍有效（SDK 缓存内存不会被复用，直到我们 `FreeImageBuffer`），`hub.clear()` 把它们释放；`stop()` 内部 `waitFramesIdle(2s)`。
- GigE 相机：心跳超时默认 30 s，意味着拔网线后最多 30 s 才收到断线事件。可以在 `open` 时把心跳超时调小（SDK 节点名需在真机 `dumpGenICamXML` 里确认，通常是 `GigeHeartbeatTimeout`），默认用 5 s，由配置决定。

### 5.4 已注册相机"重新打开"的触发源

| 触发 | 路径 |
|---|---|
| USB 插入事件 / 轮询发现 SN | `registry.update` → `Added` → reconcile → `NotFound → Opening` |
| SDK 断线回调 | `Disconnect` 事件 → Reconnecting 子状态 |
| 用户 `reset_camera` | `Faulted → Opening`，重置退避计数 |
| 配置变更（分辨率等非 live 字段） | reconcile 内 `stop → close → open → start`，`generation++` |
| core 重启 | 启动时首次枚举 + 对账 |

所有路径最终都走 `open(info, settings)`，**只有一个打开函数**，保证配置一定被应用。

## 6. FrameHub：固定槽位环形队列

### 6.1 用户的设计，结论：可以实现

> "环形队列，`std::array` 实现，不变且高缓存命中；管线只读、发布只写；没被引用的由 RAII 自动 free；slot 数小于 SDK 缓存数。"

全部成立，前提是三条：**单写者**（SDK 回调对同一相机是串行的）、**槽位存 `shared_ptr<const Frame>` 而不是帧本身**、**读者只前进自己的游标，不改槽**。这样不需要每消费者一个队列，N 个读者共享同一份环形缓冲，内存 = N_slot 个指针 + 正在被引用的帧。

### 6.2 数据结构

```cpp
namespace pv {

struct HubStats {
    uint64_t published = 0;     // publish 总次数
    uint64_t overwritten = 0;   // 被覆盖时仍无人读过的帧数（按槽计）
    uint32_t in_flight = 0;     // 当前被持有的 FramePtr 数（含槽内）
    uint32_t peak_in_flight = 0;
};

class FrameHub final : public FrameSink {
public:
    static constexpr size_t kMaxSlots = 8;

    explicit FrameHub(size_t slot_count);

    // 读端：每个消费者一个游标。
    class Cursor {
    public:
        enum class Mode { LatestOnly, Sequential };

        explicit Cursor(FrameHub& hub, Mode mode);
        FramePtr take(std::chrono::milliseconds timeout);   // 阻塞等新帧
        uint64_t skipped() const;                            // 因落后而跳过的帧数
    };

    void publish(FramePtr frame) noexcept override;     // 只在 SDK 回调线程
    size_t slots() const;
    HubStats stats() const;
    void clear();                                       // 停流前调用：释放槽内帧
};
}
```

**内存布局**：

```
FrameHub
├─ std::array<Slot, 8> slots_       // 固定 8 槽，运行期有效长度 slot_count_ ≤ 8
│    Slot { FramePtr frame; uint64_t seq; }     // 24 字节/槽，8 槽 = 192 B，几条缓存行
├─ std::atomic<uint64_t> write_seq_  // 最新写入的序号（seq 从 1 起）
├─ mutex + condition_variable         // 只用于等待新帧（无争用时无锁）
└─ 统计
```

`std::array<Slot, kMaxSlots>` 固定 8 个槽，`slot_count_` 是运行期有效长度（≤ 8）。这样没有堆分配，槽表连续，`publish` 只碰当前槽 + 原子写。

### 6.3 读写规则

**publish**（SDK 回调线程，绝不阻塞）：

```
seq = write_seq_.load(relaxed) + 1
idx = seq % slot_count_
old = std::move(slots_[idx].frame)      // 取走旧帧（可能是空）
slots_[idx].frame = std::move(frame)    // 放入新帧（shared_ptr 移动，无原子操作）
slots_[idx].seq = seq
write_seq_.store(seq, release)          // 读者用 acquire 读，看到 seq 就能看到 frame
notify_one()                            // 唤醒一个在等的 Cursor（如果有）
// old 在锁外析构 → 若是最后引用，PixelLease 析构 → FreeImageBuffer 归还 SDK
```

- 没有锁保护槽：**写者只有一个**，读者只读 `seq ≤ write_seq_` 的槽，所以不会读到正在被写的槽（写者写的槽 idx 对应的 seq > write_seq_，读者不会去读）。
- 读者拷贝 `shared_ptr` 时，写者可能正在覆盖**另一个**槽，不影响；写者覆盖**这个**槽时，读者手里已经有强引用，安全。
- `shared_ptr` 的 const 操作（拷贝）线程安全，多个读者同时拷贝同一个槽允许。
- **风险点（待验证）**：`old` 析构可能在 SDK 回调线程调用 `MV_CC_FreeImageBuffer`。合并后的代码里 `releaseFrame` 在**消费者线程**（`FrameRing::takeLatest` 后 `FramePtr` 析构）和**覆盖时**（`FrameRing::publish` 覆盖最旧帧，运行在 SDK 回调线程）都会触发——后者已经在线上跑过，但 `FrameHub` 的覆盖频率更高（每帧都可能覆盖）。验证方法：在 `publish` 里统计 `old.use_count()==1` 的次数，运行 10 分钟看是否出现 SDK 错误或死锁。若不安全，改为 `retire_queue_.push(std::move(old))`，由遥测线程每 10 ms 排空。

**take**（管线线程）：

```
Cursor::take(timeout):
    deadline = now + timeout
    loop:
        w = hub.write_seq_.load(acquire)
        if mode == LatestOnly and w >= next_seq_:
            next_seq_ = w                           // 直接跳到最新
        if w >= next_seq_:
            idx = next_seq_ % slot_count_
            // 落后太多：槽里的帧已经被覆盖（seq 不匹配），跳到最旧可用
            if slots_[idx].seq != next_seq_:
                oldest = w - slot_count_ + 1
                skipped_ += oldest - next_seq_
                next_seq_ = oldest
                idx = next_seq_ % slot_count_
            frame = slots_[idx].frame        // 拷贝 shared_ptr
            ++next_seq_
            return frame
        wait_for(cv, deadline - now)         // 等 publish 的 notify
    return nullptr
```

- `LatestOnly`（默认）：`take` 前先把 `next_seq_` 推到 `w`，只取最新；`skipped_` 记录跳过数。
- `Sequential`：逐帧，需要录制类管线用；落后超过槽数时仍会跳，并计数。
- 多个 Cursor 互不干扰；一个 Cursor 停滞不占槽（槽是共享的），只占它手里那一帧的 SDK 节点。

### 6.4 缓冲预算

```
SDK 缓存节点数 = slot_count + 消费者数 + 余量(2)
约束：slot_count < SDK 节点数（恒成立，因为多了 消费者数+2）
上限：SDK 节点数 ≤ 8（海康 SetImageNodeNum 上限按型号，需实测）
```

例：2 条管线 + slot_count=4 → 节点数 = 4 + 2 + 2 = 8。5 台相机每台 8 个 1.55 MB 节点 = 62 MB，可接受。
若节点数超限：优先减 slot_count（最少 2），再减消费者。

**为什么"slot 数 < SDK 缓存数"就不断流**：hub 里最多同时持有 `slot_count` 个帧，每个消费者手里最多 1 个（它在处理的那一帧，`take` 返回后上一帧已析构）。所以最坏情况 hub + 消费者占 `slot_count + 消费者数` 个节点，驱动至少还剩 2 个空闲节点可以 DMA 新帧。

### 6.5 不变量（写测试）

1. 任一帧的像素在最后一个 `FramePtr` 析构前不被驱动复用。
2. `publish` 不分配堆内存（槽是 `std::array`，`FramePtr` 移动）。
3. 任一 Cursor 停滞不影响其他 Cursor 收到帧。
4. `clear()` 返回后，槽内帧已全部释放（`in_flight` 只剩消费者手里的）。
5. 相机 `close()` 之前 `in_flight == 0`。
6. 并发：1 写者 + 3 读者 × 10 分钟，TSAN 无竞争、无丢帧错乱（seq 单调）。

## 7. CameraClock

设计依据是 `hikvision-timestamp-sync` skill 的实机结论（3240 帧、曝光 1 ms↔20 ms 交替）：**锚点必须用"曝光结束"的水印时戳，而不是 `DeviceTimestamp`（曝光开始）；锁存法单独用不可行。**

### 7.1 时基换算

```
dev_ts_ns = ticks × ns_per_tick          // ns_per_tick 必须是 double（10 ns 机型实测 1e8 ticks/s）
```

- `ns_per_tick` 由 `ResolveNsPerTick()` 用 `DeviceTimestamp / DeviceUptime` 比值求出（skill §1）；GenICam 标注不可信。
- 帧的**采集时刻 = 曝光开始 = `dev_ts_ns`**（这是 SLAM 要的时间点）；水印 = 曝光结束，只用来对齐主机。

### 7.2 主偏移估计（主路径：水印锚点）

每帧在 SDK 回调里顺带做，**零额外 I/O**：

```
wm_ns   = sec*1e9 + cyc*125'000 + off*20              // 水印解码（skill §4）
wm_abs  = dev_ts_ns - mod(dev_ts_ns - wm_ns, 30s)      // 用主时基解 30 s 回绕
raw     = host_arrival_ns - wm_abs                     // host_arrival = 回调入口的 CLOCK_REALTIME
offset  = min(raw) over 最近 N 帧（滑动窗口）          // 读出+USB+调度只有正向抖动 → 取最小值
```

- 取 `min` 而不是均值：`raw = 真偏移 + 非负传输延迟`，最小值最接近真值。
- 窗口 N = 64 帧（120 fps 下约 0.5 s）；窗口最小值用单调队列 O(1) 维护。
- 实测该锚点 p95 **0.12–0.17 ms**；若误用 `DeviceTimestamp` 做锚点，AE 下 p95 劣化到 **19 ms**。

### 7.3 漂移估计

设备时钟相对主机漂移实测 **+2.4～3.0 ppm（≈220 ms/天）**，必须补偿：

- 每秒记录一个 `(host_ns, offset_min)` 样本，保留最近 **600 个（10 分钟）**，最小二乘拟合 `offset(t) = a + b·t`；`skew_ppm = -b × 1e6`。
- 残差 > 3σ 的样本剔除（USB 偶发 3–10 ms 抖动）。
- 1 ms 精度约需每 7 分钟重标定；拟合后由 `skew` 自动补偿，`a` 只需每 10 分钟刷一次。
- **AE 期间不要用"相邻帧 dt"拟合速率**（曝光变化会让最小二乘拟合出假参数），只用上面的 offset-vs-time 拟合。

### 7.4 换算与有效性

```
t_unix = dev_ts_ns + (a + b × (dev_ts_ns - t_ref))        // 线性补偿后的偏移
```

```cpp
struct ClockInfo {
    double   offset_ns = 0;        // a：当前偏移
    double   skew_ppm = 0;         // b：漂移
    double   residual_ns = 0;      // offset 最小值窗口的 1σ（反映链路抖动）
    uint32_t window_frames = 0;
    uint64_t last_fit_unix_ns = 0;
    uint8_t  anchor = 1;           // 0=watermark 1=latch_fallback（见 7.5）
    bool     valid = false;
};
```

`valid = residual < 1 ms && 最近 60 s 有新样本 && 主机 PTP 锁定 && anchor == watermark`。

- 每个相机的 `ClockInfo` 随 `pv/cameras/{sn}/info` 和状态快照发布；每条 tag 观测带 `clock_valid`。
- 水印未开启时，`open()` 里尝试开启（`WatermarkEnable` / 水印项开关，节点名按机型 `dumpGenICamXML` 确认）；开不了则走 7.5。

### 7.5 降级：锁存法（仅当水印不可用）

`DeviceTimestampLatch` 命令往返 p50 0.75–1.5 ms、偶发 3–10 ms，且主机时间在命令返回后才读（偏移天然偏晚），**精度比水印差一个量级**。只在降级时用，并把 `anchor` 标为 `latch_fallback`：

- 每 2 s 一次（启动后前 30 s），之后每 10 s；多相机错开 100 ms。
- 保留 16 个样本，最小二乘 + 3σ 剔除。
- 此时 `valid` 的残差阈值放宽到 3 ms，状态里明确显示"锁存法（降级）"。

### 7.6 旧实现的问题

现有 `TimestampState`（`publisher/camera/hikcamare.cpp`）只在启动时锁存 30 次取最后一个增量，且 `increment_ns` 用 `uint64_t`——前者会漂移 220 ms/天，后者遇到 3.9 ns/tick 机型会截断。迁移时整体替换为本节设计。

## 8. 控制面

| Key | 方向 | 载荷 | 语义 |
|---|---|---|---|
| `pv/server/config/desired` | core → server（query） | JSON | 启动时拉取；server 未就绪则用本地缓存 |
| `pv/ctrl/core` | server → core（query） | JSON 命令 | 见下 |
| `pv/state/core` | core → any（pub，1–2 Hz） | JSON 快照 | 全量状态 |
| `pv/discovery` | core → any（pub） | JSON 事件 | added / removed / reconnected |

命令集合（都幂等，都返回 `{ok, revision, error?}`）：

| `op` | 参数 | 说明 |
|---|---|---|
| `set_desired` | 完整期望状态 + revision | 主路径；revision 落后则拒绝，触发 core 重新拉取 |
| `reload` | — | 重新 query `pv/server/config/desired` |
| `reset_camera` | `sn` | 从 `Faulted` 回 `Opening`，重置退避计数 |
| `rescan` | — | 立即枚举一次（用户点"扫描设备"） |
| `calib_start` / `calib_stop` | `sn`, `kind` | 交给标定管线 |

**所有命令只在 ControlThread 上执行**；Zenoh 的 query 回调只把命令放进有界队列并等待 `future`（超时 2 s）。

## 9. 遥测

```json
{
  "revision": 42, "uptime_s": 9812, "zenoh": "connected",
  "ptp": {"locked": true, "offset_us": 12},
  "devices": [{"sn": "DA1234567", "present": true, "alias": "left", "state": "Streaming"}],
  "cameras": [{
    "sn": "DA1234567", "alias": "left", "state": "Streaming",
    "fps": 119.8, "frames": 294311, "in_flight": 2, "peak_in_flight": 4,
    "clock": {"valid": true, "residual_ns": 82000, "skew_ppm": 2.1, "age_s": 3.2},
    "pipelines": [
      {"name": "apriltag", "fps": 119.5, "latency_ms": 3.2, "dropped": 12},
      {"name": "preview",  "state": "unloaded"}
    ]
  }],
  "events": [{"t": 1780000000, "kind": "camera_reconnected", "sn": "DA1234567"}]
}
```

## 10. 失败处理

| 现象 | 处理 |
|---|---|
| 取流中相机被拔出 | SDK 异常回调 `MV_EXCEPTION_DEV_DISCONNECT` → `Reconnecting`（§5.3）；GigE 靠心跳超时 |
| `MV_CC_*` 返回错误 | 记录错误码，按相机维度累计；连续 5 次 → `Faulted` |
| 管线 `onFrame` 抛异常 | 捕获、计数、继续；连续 100 次 → 停该管线并上报（不影响相机） |
| FrameHub 饱和 | `in_flight` 看门狗（500 ms 巡检，> budget 持续 1 s 报事件） |
| Zenoh 断开 | 取流与管线不中断；状态缓存；重连后补发全量快照 |
| 时钟失效 | 继续出帧，观测带 `clock_valid=false` |
| PTP 失锁 | 所有相机 `clock.valid=false`；状态里 `ptp.locked=false`，前端高亮 |
