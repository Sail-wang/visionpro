# 30 · SLAM 进程 `photonvision-slam`

> 职责：把多源测量融合成一个位姿。**不碰像素、不碰相机 SDK。**
> 独立进程的理由见 skill §4；这里只讲内部结构。

## 1. 分层

```
app/        Bootstrap · 配置 · 控制 queryable · 主循环
input/      SensorAdapter（每种传感器一个）· MeasurementQueue · 校验与去重
time/       ClockModel（每源 offset/skew）· TimeAlignedBuffer
estimator/  IFactorGraphBackend（GTSAM / Ceres / 自研最小实现）· ExtrinsicsCalibration
map/        TagMap（已知标定板位姿）· Trajectory · 持久化
output/     PosePublisher · MapPublisher · 状态遥测
```

## 2. 输入契约

订阅按**相机序列号**：`pv/cameras/{sn}/tags`（每台相机一个 key，SLAM 用 `pv/cameras/+/tags` 订阅，从 key 和 payload 的 `serial[32]` 两处都能拿到 SN）。

| Key | 类型 | QoS | 队列 | 丢弃策略 |
|---|---|---|---|---|
| `pv/cameras/+/tags` | `TagObservationArray`（POD） | DROP | 16 / 相机 | 丢最旧，计数 |
| `pv/slam/in/imu` | `Imu`（POD） | **BLOCK** | 4096 | 满则丢最旧 + 告警（不允许静默） |
| `pv/slam/in/odom` | `Odometry`（POD） | BLOCK | 512 | 满则丢最旧 |

**多机协同**：其他机器上的 core 发布到同样的 key 空间（Zenoh 多 peer/路由），时间戳已由 PTP 对齐。SLAM 不区分观测来自本机还是远端——`serial` 已经唯一。若两台机器有相同 SN（不可能，序列号全球唯一），用 `hostname/sn` 作区分。

`SensorAdapter` 接口：

```cpp
class SensorAdapter {
public:
    virtual ~SensorAdapter() = default;
    virtual std::string name() const = 0;
    virtual bool start() = 0;                          // 声明订阅
    virtual void stop() = 0;
    virtual AdapterStats stats() const = 0;            // 收到、丢弃、解析失败、最后时间戳
};
```

适配器只做三件事：解码 → 转成 `Measurement` → 入队。**不做**时间校正、不做融合。

## 3. 测量模型

```cpp
enum class MeasurementKind : uint8_t { TagArray, Imu, Odom };

struct TagArrayObs {
    int64_t stamp_ns;
    std::string serial;          // 相机序列号 → 查外参
    bool clock_valid;
    std::vector<TagObservation> tags;
};

struct Measurement {
    MeasurementKind kind;
    int64_t arrival_ns;          // 进程收到时的系统时间，用于估计链路延迟
    std::variant<TagArrayObs, ImuSample, OdomSample> data;
};
```

## 4. 队列

```cpp
template <typename T>
class BoundedQueue {          // MPSC：多生产者（zenoh 回调）单消费者（求解线程）
public:
    explicit BoundedQueue(size_t capacity, DropPolicy policy);
    bool push(T&& v);
    bool pop(T& out, std::chrono::milliseconds timeout);
    size_t depth() const; uint64_t dropped() const;
};
```

- `std::mutex + deque + condition_variable` 即可。**不用无锁队列**：争用可忽略，可读性优先。
- 所有丢弃都计数并进遥测。

## 5. 时间模型

```
t_corrected = t_raw * (1 + skew) + offset
```

- 每个源一个 `ClockModel`，默认 `offset = 0, skew = 0`（上游已对齐 PTP）。
- **相机间相对时间偏移**（可选，v2）：用 tag 观测的重投影一致性在线估计，±20 ms 搜索。PTP 已对齐时该值应接近 0，作为诊断指标。
- `TimeAlignedBuffer`：保存最近 200 ms 的 IMU 样本，按 `t_ns` 有序，供求解线程插值。
- `clock_valid == false` 的观测只用于"相对"约束，不当绝对参考。

## 6. 估计器：因子图

用户倾向因子图；多机、多传感器、在线外参优化都是因子图的自然用法。

### 6.1 后端选择

| 选项 | 优点 | 缺点 | 建议 |
|---|---|---|---|
| **GTSAM** | 因子类型齐全（IMU 预积分、BetweenPose、Prior）、固定滞后平滑器（`IncrementalFixedLagSmoother`）、文档好 | 依赖重（Boost/TBB）、Windows 构建麻烦 | **首选**，vcpkg 有 |
| **Ceres** | 轻量、Windows 友好、自动求导 | 无现成 IMU 预积分与固定滞后，需要自己写滑窗管理 | 备选，若 GTSAM 构建受阻 |
| 自研最小实现 | 零依赖 | 重复造轮子，精度与鲁棒性风险 | 只做 EKF 降级 |

**v1 已实现：内置误差状态 EKF（`slam/ekf_localizer.{h,cpp}`，`estimator: ekf`）**——IMU 传播（中值积分 + 协方差传播）、tag 位姿测量更新（6 维、马氏距离门控、`clock_valid=false` 时 σ×10）、里程计速度观测、无 IMU 时纯 tag 定位。零第三方依赖（Eigen）。因子图（`estimator: factor_graph`，GTSAM + `IncrementalFixedLagSmoother`）为 v2，接口按 `IEstimator` 隔离；若 Windows 构建不可接受，切 Ceres。

### 6.2 因子与状态

```
状态：
  X(t_i)  =  SE(3) 位姿 + 速度                      [每关键帧]
  v(t_i)  =  速度（3）
  b_a, b_g = IMU 零偏（2×3，常量节点，带随机游走因子）
  T_base_cam[k] = 相机 k 外参（SE(3)，初值 = 设计值，先验因子 σ 由用户设）
  L_m  = 标签 m 在场地图中的位姿（已知则固定，未知则优化）

因子：
  IMU 预积分因子   X(t_i), v(t_i), X(t_j), v(t_j), b_a, b_g
  Tag 因子         X(t_k), T_base_cam[cam], L_m    [每个观测一个：重投影或位姿测量]
  外参先验         T_base_cam[k]   σ = 用户配置（设计外参可信度高 → σ 小）
  标签先验         L_m   σ ≈ 0（场地图已知）
  里程计因子       X(t_i), X(t_j)（可选）
```

- **关键帧策略**：每 10 个 IMU 周期（约 5–10 ms）一个状态节点；或每次 tag 观测一个节点。固定滞后 1–2 s。
- **tag 因子形式**：v1 用"位姿测量因子"（`TagObservation` 已带相机系位姿与协方差），实现简单、与 core 解耦；v2 改为"重投影因子"（用角点，精度更高，但要传角点并知道标签尺寸——payload 已有 `corners[8]`）。
- **外参在线优化**：`T_base_cam[k]` 是变量，带先验因子。设计外参可信 → 先验 σ 小（例如 1 cm / 0.5°），优化只在观测持续不一致时微调。用户可以通过配置把某个相机设为 `extrinsics: fixed`（完全固定）或 `refine`。
- **多机观测**：其他机器的相机就是多几个 `T_base_cam[k]`——如果那台机器在机器人上。如果是在场边（固定相机），它们的位姿是 `L_cam[k]`（场地图系），同样是变量。SLAM 配置里用 `rig: robot | fixed` 区分。

### 6.3 坐标链

```
map(field) ──静态──► odom ──估计──► base_link ──外参(可优化)──► camera_optical
```

- 位姿发布两个：`pose_field`（绝对）与 `pose_odom`（连续）。
- 外参初值来自配置；优化后的外参定期（1 Hz）发布到 `pv/slam/extrinsics`，前端可显示"设计值 vs 当前估计值"的偏差。

### 6.4 降级：EKF

无 IMU / 无里程计时，因子图退化为纯 tag 定位（每个观测一个位姿测量，无运动先验）。此时用 `EkfLocalizer`（skill 原 v1 方案）更轻：状态 `[x,y,θ]`，tag 绝对位姿更新 + 马氏距离剔外点。配置 `estimator: ekf | factor_graph`。

## 7. 地图

```yaml
# config/field/tags.yaml
version: 1
coordinate_system: field
tags:
  - { id: 3, family: tag36h11, size_m: 0.1651, x: 3.51, y: 1.63, z: 0.46, roll: 0, pitch: 0, yaw: 3.14159 }
```

- `TagMap` 启动加载，支持热重载（`reload_map`）。
- `Trajectory`：环形缓冲最近 10 分钟位姿，供 UI。
- 持久化：原子写（temp + rename）。
- **地图会话独立于相机**：相机重启、core 重启都不影响。

## 8. 输出

| Key | 类型 | 频率 | QoS |
|---|---|---|---|
| `pv/slam/out/pose` | `PoseWithCovarianceStamped`（POD） | 30–200 Hz | BLOCK |
| `pv/slam/out/pose_json` | JSON 镜像 | 10 Hz | DROP |
| `pv/slam/extrinsics` | JSON：每相机设计值 + 当前估计 | 1 Hz | DROP |
| `pv/slam/state` | JSON | 2 Hz | DROP |
| `pv/slam/map` | YAML/JSON | queryable | — |

## 9. 控制面

`pv/ctrl/slam`（query，JSON）：

| `op` | 参数 | 说明 |
|---|---|---|
| `set_config` | `{config: {...}}` | 替换配置（estimator / tag_map / ekf / extrinsics）；v1 已实现 |
| `reset` / `relocalize` | `{pose?: {x,y,z,qx,qy,qz,qw}}` | 重置 EKF（v1 两者等价：重置到位姿或单位位姿） |
| `get_state` / `status` | — | 当前位姿、各计数、队列深度 / 丢弃 |
| `get_map` / `save_map` / `load_map` | — | 地图 JSON；`save_map` 原子写到配置的 `map_file` |
| `refine_extrinsics` | `{duration_s: 30}` | 收集观测，固定内参只优化外参，结果回传（**v2**，因子图） |
| `freeze_extrinsics` | `{camera_sn}` | 把当前估计值固定为先验（**v2**） |

命令在求解线程执行（通过命令队列）。

## 10. 线程

| 线程 | 数量 | 职责 |
|---|---|---|
| zenoh 回调 | N | 解码 + 入队，**不做计算** |
| 求解线程 | 1 | pop → add → optimize(budget) → 发布 |
| 输出/遥测 | 1 | 状态、日志、外参发布 |

## 11. 降级策略

| 情况 | 行为 |
|---|---|
| 无 tag 观测 | 纯 IMU/里程计递推，协方差增长，`dead_reckoning` |
| 无 IMU/里程计 | 纯 tag 定位（或切 EKF），`tag_only` |
| 时钟不可信 | 只用相对约束，上报 |
| 队列溢出 | 计数 + 告警；IMU 溢出 > 1 s → `Degraded` |
| 求解超预算 | 降低滞后窗口/迭代次数，上报 |
| 某相机 `clock_valid` 持续 false | 把该相机因子的 σ 放大 ×10，不让它主导 |

## 12. 性能预算

| 项 | 目标 |
|---|---|
| 单次固定滞后优化（2 s 窗口，200 Hz IMU，5 相机） | < 20 ms |
| EKF 更新（10 tags） | < 0.5 ms |
| 端到端延迟（tag 采集 → pose 发布） | < 40 ms（含 core 全链路 3.6–6.9 ms 实测 + Zenoh 2 跳） |
| 常驻内存 | < 400 MB |

## 13. 测试

- **回放**：`core --record <dir>` 写观测流；slam `--replay <dir>` 结果可复现（逐位比对位姿）。
- **合成轨迹**：真值轨迹 → tag 观测 + IMU，验证收敛与 NEES。
- **单元**：`ClockModel`、`BoundedQueue`、坐标变换、外点剔除。
- **外参优化测试**：给设计外参加已知扰动（2 cm / 1°），跑 30 s 观测，估计值应收敛到真值 ±20%。
