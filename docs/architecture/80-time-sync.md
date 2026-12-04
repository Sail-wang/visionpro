# 80 · 时间同步：PTP 域、时间表示与 `clock_valid`

> 用户要求：多机协同，PTP 硬件局域网时间同步，**注意时间域的选择与同步**。
> 本文给域选择、时间表示、各平台同步状态读取与失效判定。

## 1. 时间域（clock domain）选择

PTP 域是一个广播域内的时间同步范围；**同一个域内的所有时钟同步到同一个主时钟**。

| 决策 | 值 | 理由 |
|---|---|---|
| 域号 | **0** | 行业默认；除非场地已有 PTP 基础设施用了别的域 |
| 传输 | **IEEE 802.1AS（gPTP）** 优先，退回 1588 L2 | 802.1AS 支持硬件时间戳 + 链路延迟测量，机器人/车载标准；相机交换机若支持 gPTP 最好 |
| 主时钟（GM） | 场地专用 gPTP 交换机 / 一台机器跑 `ptp4l` 作 GM | **不要**让多台机器都争 GM；`ptp4l` 配 `masterOnly=1` 的那台固定为 GM |
| 硬件时间戳 | 网卡/交换机支持 `SOF_TIMESTAMPING_TX_HARDWARE` | 软件时间戳精度 ~100 µs，硬件 < 1 µs |

**PTP 域 ≠ Zenoh 域**：Zenoh 自己也有 `domain id`（默认 0），两者无关联。Zenoh 多机用 router 模式连到 server 的 router，不要靠多播 scout。

## 2. 时间表示：TAI 还是 UTC

PTP 的原生时标是 **TAI**（国际原子时，无闰秒）；日常系统时钟是 **UTC**。2026 年两者差 **37 s**（TAI = UTC + 37）。

| 决定 | 说明 |
|---|---|
| **契约与所有进程内部：Unix ns（UTC）** | 相机 SDK 的 `DeviceTimestampLatch` 对齐的是主机 `system_clock`（UTC）；ROS2、浏览器、日志都用 UTC。 |
| TAI ↔ UTC 只在**驱动边界**换算一次 | `linuxptp` 的 `phc2sys` 可以直接把 PHC 同步到 `CLOCK_REALTIME`（UTC），这样系统时钟就是 UTC 且被 PTP 锁定——**推荐**，进程完全不需要知道 TAI。 |
|闰秒 | 2017 年后没有新的闰秒；37 s 的偏移在配置里是一个常量 `tai_utc_offset_s = 37`，只有直接读 PHC 时才用。 |

**因此**：`phc2sys -s /dev/ptp0 -c CLOCK_REALTIME -w` 让系统时钟 = PTP 时钟（UTC 表示）。所有进程读 `CLOCK_REALTIME` 就得到 PTP 精度的时间。

Windows：用 Windows 自带的 **PTP 客户端**（`w32tm` 支持 PTP，需注册表 `W32Time` 的 `Type=PTP`? — 实际 Windows 原生 PTP 支持有限），更稳妥的是装 **Meinberg / Legrand PTP 客户端**，或用 Intel 网卡驱动自带的 PTP 服务把 PHC 同步到系统时钟。**Windows 的 PTP 是待验证项**（决策记录 #21）。

## 3. 相机时钟 → 主机时钟

相机有自己的硬件时钟（`DeviceTimestamp`，单位 tick）。**相机之间不直接同步**（USB 相机不支持 IEEE 1588；GigE 机型支持但本项目不依赖）。相机之间的同步通过"各自对齐主机"实现。

主机 `CLOCK_REALTIME` 被 PTP 锁定后，相机时间戳自动对齐到 PTP 域。对齐方法、精度与降级策略完整见 `10-vision-core.md` §7 与 `hikvision-timestamp-sync` skill，要点：

| 项 | 结论 |
|---|---|
| 时基 | `dev_ts_ns = ticks × ns_per_tick`，`ns_per_tick` 用 `DeviceTimestamp/DeviceUptime` 比值求（double） |
| 采集时刻 | = `DeviceTimestamp` = **曝光开始**（SLAM 用这个） |
| 主偏移锚点 | **水印时戳 = 曝光结束**；`offset = min(host_arrival − wm_abs)` 滑动窗口 |
| 精度 | 水印锚点 p95 **0.12–0.17 ms**；误用曝光开始做锚点 AE 下劣化到 19 ms；锁存法单独用 p50 0.75–1.5 ms |
| 漂移 | 设备相对主机 **+2.4～3.0 ppm（≈220 ms/天）**，offset-vs-time 线性拟合补偿 |
| 降级 | 水印不可用 → 锁存法，残差阈值放宽到 3 ms 并标记 |

**PTP 解决的是"主机之间"的同步，不是"相机到主机"的同步。** 多机协同时总误差 = PTP 主机间偏差（< 10 µs 硬件时间戳）+ 各相机到主机的 USB 抖动（~0.1–0.2 ms）。后者是天花板，软件层面无法再降；需要更高精度时用硬件触发或 GigE+PTP 机型。

## 4. IMU / 里程计 / 其他传感器

- 传感器驱动必须用 `CLOCK_REALTIME` 打时间戳（不是 `MONOTONIC`），且该驱动所在主机被 PTP 锁定。
- 若传感器自带硬件时间戳且不是 UTC：驱动里用固定 offset 换算（配置项），并在 payload 里标 `clock_source`。
- 现有 `test/` 目录下的时间戳对齐实验（`hkcamera-frame-id` 会话）是这个方向的起点。

## 5. 多机协同

```
机器 A (robot, 155H)  ──┐
机器 B (robot, Q8B)   ──┼── gPTP 交换机 (GM) ── Zenoh router (server, 任意一台或独立)
机器 C (field, 固定)  ──┘
```

- 每台机器 `phc2sys`/PTP 客户端锁定到 GM。
- 每台机器跑自己的 `photonvision-core`，发布 `pv/cameras/{sn}/tags` 到 router。
- SLAM 可以在任意一台机器上跑，订阅所有 tags；时间戳直接可比。
- **主机 PTP 失锁**的机器：它的 core 把所有观测 `clock_valid=false`；SLAM 降低这些观测的权重或丢弃。

## 6. 同步状态读取与 `clock_valid`

| 平台 | 锁定状态 | 偏差 |
|---|---|---|
| Linux | `pmc -u -b 0 GET CURRENT_DATA_SET` → `gmPresent`, `master_offset`；或 `timedatectl show-timesync` （NTP 的不行，要 PTP 的） | `phc2sys` 的 `phc-offset` 日志 / `ts2phc` |
| Linux (gPTP) | `ptp4l` 的 `LOCAL_CLOCK` vs `GM` 偏差 | `pmc GET CURRENT_DATA_SET` 的 `offsetFromMaster` |
| Windows | PTP 客户端软件的状态接口（ Meinberg 的 `/PTP/status`）| 待验证 |

core 的健康线程每 1 s 读一次，写进 `ptp: {locked, offset_us, age_s}`：

```
locked  = gmPresent && |offset_us| < 1000 && age_s < 5
```

`ClockInfo.valid = camera_residual_ok && ptp.locked`。每条观测带 `clock_valid`。

## 7. 验证实验

1. 两台机器 PTP 锁定后，各自每 100 ms 打一次 `CLOCK_REALTIME` 到日志，比对偏差分布（应 < 10 µs 硬件时间戳，< 100 µs 软件时间戳）。
2. 两台相机拍同一个 LED 闪烁（1 Hz，硬件驱动），用 tag 观测时间戳反推闪烁时刻，两相机差应 **< 0.3 ms**（各自 USB 抖动 p95 ≈ 0.15 ms 的叠加）；若 > 1 ms 先查是否误用了曝光开始做锚点。
3. 拔掉一台机器的 PTP 网线：5 s 内 `ptp.locked=false`、所有观测 `clock_valid=false`。
4. 闰秒/TAI：确认 `phc2sys` 配置是 `-w`（UTC）而不是 TAI，否则所有时间戳差 37 s。
