---
name: hikvision-timestamp-sync
description: 处理海康（Hikvision MVS）相机的时标。编辑 publisher/camera/hikcamare.cpp 的时间戳换算、排查时间戳异常、或需要把相机采集时间对齐到主机时间（尤其开自动曝光/水印）时使用。
---

# 海康相机时标：换算、水印与主机时间对齐

本仓库（`publisher/camera/hikcamare.cpp`，时标映射在 `TimestampState`，
帧交付在 `DeliverFrame`）通过 MVS SDK 取流并把设备时标写入帧元数据/`header.stamp`。
下面全部结论都在实机（USB3 Vision, SN DB0896198,
1440×1080 mono8 @30fps, `PayloadSize=1555200`, SuperSpeed）上测过，附数字可作为回归基线。

## 1. DeviceTimestampIncrement 可能是「tick 频率」，不是 ns/tick

**症状**：`header.stamp` 是垃圾值（如 sec=6029314787），且与开机时长无关地看着像溢出。

**根因**：该机型 `DeviceTimestampIncrement = 100000000`，GenICam XML 却标 `ns/tick`。
实际是 **1e8 ticks/s（10 ns/tick）**。`ticks × increment` 在 u64 里直接溢出
（开机 3 小时就有 1.2e12 ticks）。

**判定方法（不依赖文档，用设备自身证据）**：

```cpp
MVCC_INTVALUE_EX up{}, ts{};
MV_CC_GetIntValueEx(h, "DeviceUptime", &up);     // 单位：秒
MV_CC_GetIntValueEx(h, "DeviceTimestamp", &ts);  // 单位：tick
double ticks_per_s = (double)ts.nCurValue / (double)up.nCurValue;  // 实测 1.0000e8
double ns_per_tick = 1e9 / ticks_per_s;                            // ≈10.0
```

再与 `reported` 比对：`1e9/reported ≈ ns_per_tick` ⇒ reported 是 Hz；`reported ≈ ns_per_tick` ⇒ 是 ns/tick。
本仓库已封装为 `ResolveNsPerTick()`（优先用 uptime 比值，uptime < 60 s 时按量级判断）。

**硬性要求**：`ns/tick` 必须是 `double`（10 ns 用整数也对，但 3.9 ns 这类就不行），
不要用 `uint64_t increment_ns` 存。

## 2. DeviceTimestamp = 曝光「开始」；水印时戳 = 曝光「结束」

验证方法（可靠，不受自动曝光干扰）：**在一次采集内交替改曝光**，看
`DeviceTimestamp − 水印时戳` 是否随曝光变化。

实测：曝光 1000 µs ↔ 20000 µs 交替，两者差值恰好 19.000 ms（残差跨度 19 002 070 ns）。
固定曝光时两者只差 10 ns（量化），**这是巧合，不要据此认为二者等价**。

推论：
- `header.stamp = DeviceTimestamp` = 采集时刻（曝光开始）→ 语义正确，保留
- 水印时戳 = 曝光结束，**不能**直接当采集时刻
- 该机型 `fExposureTime` 恒为 0，SDK 不报曝光时长

## 3. 水印（水印信息）在本机型走「私有协议」，且写进图像首行

`MVS\Applications\doc\User_Manual_Chinese\GUID-AF702095-28BC-4E1A-9704-5B27A93D825A.html`（「水印信息」）：
支持 Chunk 的走 Chunk，否则走**相机私有协议**。本机型 `ChunkModeActive` 读取返回
`0x80000109`（节点不可用）⇒ 走 `FrameSpecInfo`。

- 每个水印项占**图像 row0 的 4 个字节 = 4 个像素**（`FrameSpecInfoSelector`:
  0=Timestamp, 1=Gain, 2=Exposure, 3=BrightnessInfo, 5=Framecounter, 6=ExtTriggerCount,
  7=LineInputOutput, 8=ROIPosition）。每项是**独立布尔**，开关方式：先
  `SetEnumValue("FrameSpecInfoSelector", item)`，再 `SetBoolValue("FrameSpecInfo", on)`。
- 发布零拷贝原始缓存时这些像素会直接进话题；需要保图就在发布前裁掉/恢复首行前 N 个像素。
- 判断「首行是否被改写」要用**同场景 A/B 对照**。在纹理场景下用
  `|row0-row1|`、`差异>16 的像素数` 这类指标会被场景内容淹没，得出错误结论（曾误判为 43 像素）。

**SDK 已解析好三个字段**，不需要解码像素：
`nSecondCount / nCycleCount / nCycleOffset`。

## 4. 水印时戳的编码（实测，1400 帧 100% 自校验通过）

若要从图像字节还原（或校验），布局是：

```
u32 = row0[0] | row0[1]<<8 | row0[2]<<16 | row0[3]<<24   // 小端，紧跟下一个水印项
offset   = u32 & 0x3FFF          // 20 ns 单位，0..6249（等于 nCycleOffset）
wm_cycle = u32 >> 14             // == nSecondCount*8192 + nCycleCount
sec      = wm_cycle / 8192       // 0..29，每 30 s 回绕
cycle    = wm_cycle - sec*8192   // 0..7999  (8 kHz)
t_wm     = sec*1e9 + cycle*125000 + offset*20    // ns
```

**坑**：水印的「秒」按 **8192** 个 cycle 计，而 SDK 的 `nCycleCount` 按 **8000** 进 1 秒。
把 4 字节当线性计数解码会出现**每秒 192 cycle（24 ms）的台阶**，得到锯齿。

## 5. 对齐主机时间的最好方法（AE 场景尤其重要）

**配方**：`DeviceTimestamp` 做唯一时基；用「主机到达 − 水印时戳(曝光结束)」估计
设备↔主机偏移；再用该偏移把 DeviceTimestamp 换算到主机时间。

```cpp
int64_t wm_ns = (int64_t)sec*1'000'000'000LL + (int64_t)cyc*125'000LL + (int64_t)off*20LL;
const int64_t W = 30LL*1'000'000'000LL;                              // 水印 30 s 窗口
int64_t wm_abs = dev_ts_ns - (((dev_ts_ns - wm_ns) % W) + W) % W;    // 用主时基解卷绕（差=曝光量）
offset = min_over_window(host_arrival_ns - wm_abs);                  // 与曝光长度无关的常量
host_time(dev_t) = dev_t + offset;
```

**为什么必须用「曝光结束」当锚点**：`主机到达 − 曝光结束`（读出+USB+调度）与曝光长度无关；
`主机到达 − 曝光开始` 会随曝光线性变化（实测拟合斜率 0.99~1.00）。

实测（3240 帧，曝光 1 ms ↔ 20 ms 剧烈变化，前 5 s 定标、后 25 s 检验）：

| 锚点 | 偏移抖动 p95 |
|---|---|
| DeviceTimestamp（曝光开始） | 19 088 µs ❌ |
| 水印时戳（曝光结束） | **122 µs** ✅ |

固定曝光时两者都是 p95 ≈ 0.12–0.17 ms；设备时钟相对主机漂移 **约 +2.4~3.0 ppm（≈220 ms/天）**，
1 ms 精度约需每 7 分钟重标定，或做线性拟合补偿。

**其他要点**
- 锁存法（`DeviceTimestampLatch`）单独用不可行：命令往返 RTT p50 0.75–1.5 ms、偶发 3–10 ms，
  比帧数据估计（p95 0.1–0.2 ms）差一个量级；且主机时间是在命令返回后才读的，偏移天然偏晚。
- `nHostTimeStamp` 是 **ms since Unix epoch**（1 ms 量化），与主机同速率，只能做粗参照。
- 曝光在采集期间变化时，「相邻帧 dt = a·Δcycle + b·Δoffset」的最小二乘会失效（拟合出
  8006 Hz / 模 2483 之类的假参数）。此时回退到规范值 `125000 ns/cycle, 20 ns/offset, 模 6250`。

## 6. 不能用/不想用水印时的降级方案

1. **锁定曝光或压窄 AE 范围**：两锚点等价；AE 范围 1–6 ms 则有 ≤5 ms 误差。
2. 水印加开 Exposure 项（落在 row0 字节 4..7，单位 µs），扣掉每帧曝光——注意实测该值与帧
   有**一帧时序歧义**（本帧拟合斜率 0.992 / 下一帧 1.004，残差 sd 224 µs vs 39 µs），需实测确认。
3. 每帧读 `ExposureTime` 节点：增加 I/O 时延，同样有 1 帧歧义。

## 7. 精度天花板

| 方案 | 典型精度 |
|---|---|
| DeviceTimestamp + 水印锚点 | p95 0.12–0.17 ms（USB3 无 PTP 时软件可达最优）|
| 硬件触发 + 记录触发脉冲时刻 | ~10–50 µs |
| GigE + PTP (IEEE 1588) | 亚 µs ~ µs |
| GPS / IRIG-B | < µs，绝对时间 |

剩下的 ~0.1 ms 是 USB 调度抖动，软件层面无法再降。

## 8. 相机的其他坑（同一次排查中确认）

- `chUserDefinedName` 未设置时 `userDefinedName()` 为空。本分支的 `activate()` 已回退到 SN
  （`frame_id = cam_name_.empty() ? sn_code_ : cam_name_`），改动这块时别把回退去掉。
- 帧交付里**不要加每帧 printf**：早期版本在 `PublishFrame` 用了 `#ifdef NDEBUG`（写反了），
  Release 会刷屏。现在 `DeliverFrame` 无逐帧打印，保持这样。
- `test/` 在 `.gitignore` 里（本地实验目录）。实验工具不在仓库中，需要时按
  `test/CMakeLists.txt` + `camera_time_sync.cpp` 重建；判据/回归基线见本文各节数字。

## 9. 复现实验的检查清单

1. `--probe`：确认 `DeviceUptime/DeviceTimestamp` 比值、水印项开关、`USBSpeedMode`、`PayloadSize`
2. 固定曝光 + 导出 row0：确认水印字节布局、编码常数、自校验 100%
3. **交替曝光**（单次采集内切 A/B）：确认 `DeviceTimestamp` = 曝光开始、水印 = 曝光结束
4. 前 5 s 定标、后 N s 检验：对比两种锚点的 p95，验证 AE 下的改善
5. 结束时恢复相机原设置（水印项 / 曝光模式），并复核一次
