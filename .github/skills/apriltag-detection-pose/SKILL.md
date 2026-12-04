---
name: apriltag-detection-pose
description: AprilTag 检测与位姿解算的选型、参数、坐标约定和实测性能预算。实现/调优 AprilTag 管线、评估 100 fps 可行性、把 tag 观测接入 SLAM 前端、或在 OpenCV 与官方 AprilTag 库之间做选择时加载。含 155H @1440×1080 实测数据与三个必踩的坑。
---

# AprilTag：检测、位姿与性能预算

> 所有数字都在实机测过（Intel Core Ultra 7 155H，6 P-core + 8 E-core + 2 LP-E）。
> 换平台/换分辨率要重新测，但**选型、坐标约定、坑**不变。

## 0. 何时用本文

- 实现或修改 AprilTag 管线（`IPipeline` 的一个实现）。
- 判断某个分辨率/帧率组合在目标硬件上是否可行。
- 把 tag 观测接进 SLAM 前端，需要统一坐标系与时标语义。
- 纠结用官方 AprilTag 库还是 OpenCV `objdetect`。

## 1. 选型：官方 AprilTag C 库，不是 OpenCV

| 方案 | 依赖 | 家族 | 结论 |
|---|---|---|---|
| **AprilTag 官方 C 库 3.4.5** | vcpkg `apriltag`（`a0df28c` 基线已有该 port） | 全家族（36h11 / 41h12 / 52h13 / Circle / Aruco …） | **默认选它** |
| OpenCV `objdetect` ArUco | 已有 `opencv_world4120` | 只有 `DICT_APRILTAG_16h5/25h9/36h10/36h11` | 仅原型或对照 |
| PhotonVision 整套 | 重 | 视配置 | 只借鉴坐标约定与 MultiTag，不引入 |

同条件（1456×1088，3 个标签 2.0/2.5/3.0 m，模糊 σ=0.8 + 噪声 σ=2.5 DN）：

| 方案 | p50 | 角点 RMS | 平移误差 | 旋转误差 |
|---|---|---|---|---|
| AprilTag dec=2 | **5.3 ms** | 0.730 px | **5.41 mm** | 2.05° |
| OpenCV subpix | 9.3 ms | **0.438 px** | 7.65 mm | **1.38°** |
| OpenCV APRILTAG dec=2 | 8.2 ms | 0.655 px | 4.40 mm | 3.18° |
| OpenCV APRILTAG dec=1 | **337 ms** | — | — | 见 §4 坑 3 |

降到 0.4 MP 后 OpenCV 明显退化（OpenCV subpix：27.3 mm / 6.6°；AprilTag：9.1 mm / 3.45°）。
OpenCV 的角点略更细，但**位姿误差更大**，且不支持 41h12。

## 2. 检测与解码原理（够用版）

1. **四边形候选**：梯度聚类 + union-find 分组 + 拟合 4 条边（`quad_decimate` 决定在降采样图上做）。
2. **解码**：单应把候选映射到规范网格 → 局部阈值 → 逐格采样 → 与家族码本比汉明距离（≤2，`add_family_bits(td, tf, 2)`）→ 得到 `id` / `hamming` / `decision_margin`。
3. **角点精化**：`refine_edges` 沿梯度把 4 条边重新拟合（quad_decimate>1 时应开启；只贵约 3%）。

门控建议：`hamming > 0` 丢弃；`decision_margin` 过低丢弃；平面二义性 `err2/err1 > 0.2` 丢弃。

## 3. 位姿：10 次正交迭代，不要用 50 次

```cpp
apriltag_detection_info_t info{det, tag_size_m, fx, fy, cx, cy};

// ❌ estimate_tag_pose 内部固定 50 次迭代 + 双解，3 个标签要 2.8 ms
// ✅ 显式迭代次数：10 次与 50 次精度无可测差异，成本降到 1/5
double e1 = 0, e2 = 0;
apriltag_pose_t p1{}, p2{};
estimate_tag_pose_orthogonal_iteration(&info, &e1, &p1, &e2, &p2, 10);
// e2 == HUGE_VAL / p2.R == nullptr 表示只有一个解
// p1.R: 3x3, p1.t: 3x1（相机系）
matd_destroy(p1.R); matd_destroy(p1.t);
if (p2.R) { matd_destroy(p2.R); matd_destroy(p2.t); }
```

3 个标签的位姿成本（155H，单线程）：

| 方法 | p50 |
|---|---|
| `estimate_tag_pose`（50 次 + 双解） | 2.79 ms |
| 正交迭代 20 次 | 0.99 ms |
| **正交迭代 10 次** | **0.56 ms** |
| 正交迭代 5 次 | 0.33 ms |
| 单应分解（不精化） | 0.01 ms |
| OpenCV `solvePnPGeneric(IPPE_SQUARE)` | 0.11 ms |

`tagsize` 的定义是**检测角点之间的距离**（白/黑边框交界处），不是整张纸的外沿。
填错会得到成比例的尺度误差。

### 二义性

平面目标有两个局部极小（翻转解）。用 `err2/err1` 作为 ambiguity，`> 0.2` 丢弃
（与 PhotonVision 同阈值）。多标签联合解算可直接消掉二义性。

## 4. 坐标约定与三个必踩的坑

### 约定

- **官方库**：相机 `x 右 / y 下 / z 前`；标签 `x 右 / y 下 / z 入标签`。
  正对标签时 **R ≈ I**，`t ≈ (0,0,d)`。
- **OpenCV IPPE_SQUARE**：物点必须是
  `[(-h,+h,0), (+h,+h,0), (+h,-h,0), (-h,-h,0)]`（y 向上、z 出标签面），
  正对时 **R ≈ diag(1,-1,-1)**。换算：`R_apriltag = R_cv * diag(1,-1,-1)`。
- **PhotonVision / WPILib**：相机 `x 前 / y 左 / z 上`；标签 `x 朝外 / y 右 / z 上`。
  两者都要显式基变换，不能混用。

### 坑 1：OpenCV 的码字与官方打印图差 180°

逐位比对确认：`rot180(OpenCV 8×8) == AprilTag 内层 8×8`，**64/64 位一致**。
所以 OpenCV 在**官方打印的标签**上返回的 corner 0 落在物理**左下角**（顺序 BL,BR,TR,TL）。
直接配 IPPE 的 y-up 物点会得到**恒定 180° 平面内偏航**（平移不受影响）。

```cpp
// 修法：把角点循环右移 2 位后再 PnP
std::vector<cv::Point2f> ordered = corners[k];
std::rotate(ordered.begin(), ordered.begin() + 2, ordered.end());
cv::solvePnPGeneric(obj, ordered, K, D, rvecs, tvecs, false,
                    cv::SOLVEPNP_IPPE_SQUARE, cv::noArray(), cv::noArray(), rmse);
```

用官方库 + 官方打印图则没有这个问题。**混用生成器与检测器时必须验证朝向。**

### 坑 2：`R_apriltag = R_cv * diag(1,-1,-1)`

把 OpenCV 位姿接进 SLAM 前必须做这一步，否则每条观测都带 180° 系统偏差
（而且二义性门控会失效，因为翻转解与被测解看起来同样合理）。

### 坑 3：OpenCV `CORNER_REFINE_APRILTAG + aprilTagQuadDecimate=1`

1456×1088 上实测 **337 ms/帧**（同条件其他配置 1.5–9 ms）。这是 4.12 的实现问题。
非要用 OpenCV 就选 `CORNER_REFINE_SUBPIX`，或 `CORNER_REFINE_APRILTAG` 且 decimate ≥ 2。

## 5. 性能预算：155H @ 1440×1080，目标 100 fps

测试场景：3 个标签（0.10 / 0.15 / 0.20 m，1.4 / 2.0 / 2.8 m），模糊 σ=0.8、噪声 σ=2.5 DN，
Release `/O2 /arch:AVX2`，绑定 6 个 P-core，`HIGH_PRIORITY_CLASS`，交流电。

### 5.1 仅检测（1440×1080）

| 配置 | p50 | p99 | p50 fps | p99 fps |
|---|---|---|---|---|
| t=4, dec=1 | 17.13 ms | 19.75 ms | 58 | 51 |
| t=4, dec=2 | 5.16 ms | 6.84 ms | 194 | **146** |
| **t=4, dec=3** | **2.59 ms** | **4.53 ms** | **386** | **221** |
| t=4, dec=4 | 1.54 ms | 2.64 ms | 650 | 378 |
| t=4, dec=3, refine=off | 2.51 ms | 4.79 ms | 399 | 209 |

**`nthreads` 2→4→6 基本无差别**（5.02 / 5.16 / 5.17 ms）：四边形检测是串行的，
只有解码并行。要靠 `quad_decimate` 和 ROI，不要靠加线程。

精度代价可忽略（1456×1088 条件）：dec=3 为角点 0.730 px / 平移 5.60 mm / 旋转 2.07°，
dec=2 为 0.730 px / 5.41 mm / 2.05°。

### 5.2 全链路（dec=3，3 标签）

| 阶段 | p50 | p99 |
|---|---|---|
| BayerRG8→GRAY（1.56 MP） | 0.47 ms（12 线程 0.24） | 0.90 ms |
| 检测（t=4, dec=3） | 2.59 ms | 4.53 ms |
| 位姿（3 标签，10 次迭代） | 0.56 ms | 1.43 ms |
| **合计** | **3.62 ms ≈ 276 fps** | **6.86 ms ≈ 146 fps** |

**单相机 100 fps 有余量**（p99 约 146 fps，不含发布）。

### 5.3 跟踪快通道（ROI）

上一帧位姿附近取 ROI（203×206，占全图 2.69%）+ 位姿：

| 配置 | p50 | p99 |
|---|---|---|
| t=2, dec=2 | **1.32 ms** | **2.05 ms** |
| t=2, dec=1 | 1.70 ms | 2.72 ms |

推荐：**全图检测 10–15 Hz + 帧间 ROI/光流跟踪 100 Hz**。多相机时这是必需品。

### 5.4 多相机（仅检测，6 个 P-core）

| 配置 | 每相机 p50 / p99 | 聚合 |
|---|---|---|
| 2 相机 dec=2, t=2 | 8.06 / 12.25 ms（p99 ≈ 82 fps） | 225 fps |
| 2 相机 dec=3, t=2 | 3.72 / 6.52 ms（p99 ≈ 153 fps） | 477 fps |
| 3 相机 dec=3, t=2 | 5.56 / 9.09 ms（p99 ≈ 110 fps） | 517 fps |

- 1 相机：dec=3 余量很大，dec=2 也能过 100 fps。
- 2 相机：dec=3；dec=2 的 p99 略欠。
- 3 相机：dec=3 贴着 100 fps（加 Bayer + 位姿后约擦线），建议 ROI 跟踪或 dec=4。
- ≥4 相机：必须 ROI 跟踪。

## 6. 推荐配置

```cpp
apriltag_detector_t* td = apriltag_detector_create();
apriltag_family_t*  tf = tag36h11_create();
apriltag_detector_add_family_bits(td, tf, 2);   // 最多纠 2 bit

td->nthreads          = 4;      // 4 以后无收益
td->quad_decimate     = 3.0f;   // 1440×1080 默认；远距小标签改 2.0
td->quad_sigma        = 0.0f;
td->refine_edges      = true;   // 关掉只快 3%
td->decode_sharpening = 0.25;
```

`quad_decimate` 与最小可检标签尺寸（经验值，1440×1080）：

| dec | 最小标签边长 |
|---|---|
| 2 | ≥ 40 px |
| 3 | ≥ 60 px |
| 4 | ≥ 90 px |

解码可靠下限约 60 px；毫米级位姿建议 ≥ 120 px。
0.10 m 标签在 2 m 处只有约 73 px——这时旋转误差到 3–6° 是信息量不足，不是库的问题。

## 7. 工程约束（不满足则达不到 100 fps）

1. **带宽**：1440×1080×1 B×100 fps = **155.5 MB/s = 1.24 Gbps**。
   - USB3（5 Gbps）没问题。
   - **GigE 1 Gbps 做不到**（实用上限约 110–118 MB/s → 约 70 fps）。必须 USB3 / 10GigE，或降分辨率。
   - 检查 `DeviceLinkThroughputLimit` 未被限速；`kImageBufferNodes=8` 在 100 fps / 5 ms 处理下够用。
2. **检测必须在视觉核心进程内**（见 `system-architecture`）：原始像素不出进程，
   1.55 MB × 100 Hz 过 Zenoh 会引入 1–3 ms 抖动。管线拿 `pv::Frame` 只读视图，直接喂 `image_u8_t`：
   ```cpp
   const pv::FrameMeta &m = frame.meta();
   image_u8_t im{static_cast<int>(m.width), static_cast<int>(m.height),
                 static_cast<int>(m.step), const_cast<uint8_t *>(frame.data())};
   ```
3. **电源计划**：同一份代码在“平衡”计划下首次运行 dec=2 是 8.8 ms / p99 11.6 ms（87 fps），
   暖机后 5.16 / 6.84 ms。**部署机固定高性能计划**，否则 p99 被降频吃掉。
4. **绑核**：检测线程绑逻辑 0–11（6 个 P-core），别落到 E-core / LP-E（12–21），那边慢 2–3 倍。
   多相机时每相机一个线程分绑不同 P-core 掩码（0x3, 0xC, 0x30, 0xC0）。
5. **OpenCV 线程数**：`cv::setNumThreads(1)` 或显式小数，避免与管线线程超订。

## 8. 标定与外参

- 按 SN 标定，锁死分辨率 / binning / 对焦；RMS 0.3–0.5 px。
- `CameraInfo` 的 `K` / `D` / `P` 必须真实填写（当前实现曾只填 header/height/width，会导致位姿全错）。
- 检测前用 `P` 当 `K`、`D=0` 做一次去畸变，或把 `K,D` 传给 PnP；**不要两者都做**（重复去畸变）。
- 分辨率、binning、ROI 变化后必须重标。

## 9. 接入 SLAM 前端

- tag 观测是**稀疏、带 ID 的 6-DoF 观测**：是 SLAM 的观测前端（landmark front-end），
  不是完整 VO/VIO 前端。后端（EKF / 位姿图 / BA）、初始化、外参、时延补偿仍要自己做。
- 发布 `pv_msgs/TagObservation[]`（每相机一个 key 或带 `camera_id`，见 `system-architecture` §5）：
  `header`、`camera_id`、`id`、`corners[4]`、`pose`（相机系）、`covariance`、
  `decision_margin`、`hamming`、`ambiguity`。
- **时间戳语义**：沿用 `DeviceTimestamp`（曝光开始）→ Unix ns，
  与 `hikvision-timestamp-sync` 的结论保持一致；不要改成“读出完成”。所有传感器共享同一时间基
  （见 `system-architecture` §7）。
- 位姿协方差可以从角点噪声 + 标签像素尺寸传播；至少把 `ambiguity` 和 `hamming` 带上，
  让后端能按质量加权。
- 多标签：把视场内所有角点一起做 PnP（`SOLVEPNP_SQPNP` 或迭代 BA），
  消除单标签二义性，精度约按 √N 提升。

## 10. 复现清单

1. 生成 3 个标签（0.10 / 0.15 / 0.20 m）贴在 1.4 / 2.0 / 2.8 m，视角各带 8–20° 倾斜。
2. 固定 `fx=fy=1440`（或按实际标定），`cx,cy` 取图像中心。
3. 每个配置先跑 5 帧预热，再跑 ≥100 帧；输出 p50 / p90 / p95 / p99，不只看均值。
4. 对比 `dec=1..4` × `nthreads=2/4/6`，以及 `refine_edges` 开/关。
5. 精度用**真值角点重投影**（pose 重投影 RMS）和真值位姿的平移/旋转误差同时看。
6. 多相机用多个线程各绑一个 P-core 掩码，统计聚合吞吐。

## 11. 已知坑汇总

- OpenCV 码字与官方打印图差 180°（§4 坑 1）。
- 两库标签坐标系差 `diag(1,-1,-1)`（§4 坑 2）。
- OpenCV `CORNER_REFINE_APRILTAG + decimate=1` 337 ms（§4 坑 3）。
- 正对标签的平面二义性；靠 `err2/err1 > 0.2` 或联合多标签消除。
- `tagsize` 填成纸张外沿 → 尺度按比例错。
- 用 `estimate_tag_pose`（50 次迭代 + 双解）做 100 fps 预算 → 位姿就把预算吃掉一半。
- 加线程不会让检测变快（四边形检测串行）。
- 检测落到 E-core → p99 翻倍。
- GigE 链路跑 100 fps → 物理不可能。
- 逐帧 `printf`/日志 → 直接影响帧率（参见 `hikvision-timestamp-sync` 的同类坑）。

## 12. 更新本文

- 换平台 / 换分辨率 / 换相机接口 → 重测并更新 §5 表格，注明条件。
- 新增家族或换标签尺寸 → 更新 §6 的像素预算。
- 发现新的坐标或 API 坑 → 追加到 §11，一句话 + 触发条件。
- 架构层面的变化（管线位置、消息契约）→ 改 `system-architecture`，本文只保留 AprilTag 专属内容。
