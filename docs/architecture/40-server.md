# 40 · 服务后端 `photonvision-server`

> 职责：Web API、配置持久化、进程编排、预览转发。**不在数据面上。**
> 它是配置的**唯一写入者**，也是期望状态的来源。
> 前端是**纯静态页面**，默认**暴露到局域网、无 token**（用户决定；见 §8）。

## 1. 技术选型

**C++17 + cpp-httplib + nlohmann/json + yaml-cpp + zenoh-cpp + WebCodecs**

| 理由 | 说明 |
|---|---|
| 单一工具链 | 与 core/slam 共用 CMake、vcpkg、`libs/wire`、日志 |
| 复用编解码 | 状态/命令的 JSON 结构与 C++ 结构体一套定义 |
| 无额外运行期 | 部署就是几个 exe + 一个静态目录 |
| 前端参考 PhotonVision | **v1 用纯静态页面（无框架、无构建）**，`web/` 直接由 server 托管；WebCodecs 解 H.264。Vue/Vite 构建留给 v2（若页面复杂到需要） |

## 2. 分层

```
http/          Router · REST handlers · WebSocket · 静态资源
config/        ConfigStore（校验/迁移/原子写/历史）· Schema
orchestration/ ProcessSupervisor · DesiredStateBuilder · StateCache
zenoh_client/  Session · QueryClient · StateSubscriber · PreviewBridge（H.264 透传）
web/           前端构建产物（`--web-root` 指定目录；默认 `<exe_dir>/web`）
```

## 3. 配置存储

### 3.1 文件与写入规则

- 路径：`config/photonvision.yaml`；历史：`config/history/<revision>.yaml`（保留 20 个）。
- **原子写**：写 `*.tmp` → `FlushFileBuffers` → `MoveFileEx(REPLACE_EXISTING|WRITE_THROUGH)`（Linux：`fsync` + `rename`）；写前复制旧文件为 `*.bak`。
- **单写者**：只有 ConfigStore 写文件；core/slam 永不写配置。
- **revision 单调递增**：下发带 revision，core/slam 落后则拒绝并重新拉取。
- **并发保护**：`PUT /config` 需要 `If-Match: <revision>`；不匹配返回 409。

### 3.2 相机以序列号为主键

```yaml
version: 1
zenoh: { endpoints: ["tcp/0.0.0.0:7447"], mode: router }
cameras:
  - serial: DA1234567          # 主键，来自设备发现；不可改
    alias: left                # 显示名，可改
    driver: hik
    enabled: true
    settings: { pixel_format: Mono8, width: 1440, height: 1080, fps: 120, exposure_us: 4000 }
    pipelines:
      - { type: apriltag, name: tags, config: { family: tag36h11, tag_size_m: 0.1651 } }
      - { type: preview,  name: preview, config: { max_width: 1280, fps: 30, bitrate_kbps: 4000, encoder: [qsv, mf, x264] } }
    intrinsics: { model: pinhole_radtan, fx: 1123.4, fy: 1123.9, cx: 719.1, cy: 539.7, dist: [-0.18, 0.04, 0, 0], rms_px: 0.21 }
    extrinsics: { parent: base_link, xyz_m: [0.2, 0.0, 0.3], rpy_rad: [0, 0, 0], mode: refine }   # 设计值 + SLAM 在线优化
slam:
  enabled: true
  estimator: factor_graph
  fixed_lag_s: 2.0
  map: field/tags.yaml
```

校验：
- `serial` 唯一；`alias` 唯一；
- 每相机管线 ≤ 3 且 `name` 唯一；preview 最多一个；
- 分辨率/帧率/曝光在相机能力范围内（能力来自 core 上报）；
- 未知字段报错。

## 4. 编排

### 4.1 启动顺序

1. 加载配置（失败则只读模式）。
2. 打开 Zenoh session（**router 模式**：server 自己当路由器，core/slam 和其他机器都连它，这样"谁先启动"无所谓）。
3. 启动子进程（`--no-spawn` 时只连接）：
   - `photonvision-core --config config/photonvision.yaml`
   - `photonvision-slam --config config/photonvision.yaml`
4. 等待 `pv/state/core` 与 `pv/slam/state`（超时 10 s → 报错但继续服务）。
5. 比较 revision，落后则 `set_desired`。
6. 监督循环。

### 4.2 监督

| 事件 | 处理 |
|---|---|
| `pv/state/core` 超过 3 s 未更新 | 标记 `unresponsive`，5 s 后仍未恢复 → 重启 |
| 进程退出码非 0 | `1→2→4→8→30 s` 退避重启；30 分钟 5 次 → 停止重试 |
| 配置下发失败 | 保留旧 revision，页面提示 |
| 手动重启 | 先 stop（等确认）再 start |

Windows 用 Job Object（`KILL_ON_JOB_CLOSE`）；Linux 用 `prctl(PR_SET_PDEATHSIG)`。子进程输出到 `logs/<process>.log`，按天轮转保留 7 天。

### 4.3 设备发现页面流

```
core 枚举 → pv/discovery {added, sn}  →  server StateCache 更新 devices 列表
UI 设备页显示：已配置相机（有 alias） / 发现未配置（只有 sn）
用户点"添加" → 选 alias、分辨率、管线 → PUT /config → server 下发 set_desired → core 打开
```

## 5. HTTP API

前缀 `/api/v1`。

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/health` | 进程与依赖状态 |
| GET | `/devices` | 所有发现的设备（含未配置） |
| GET | `/cameras` | 已配置相机 + 能力 + 当前状态 |
| GET | `/cameras/{sn}/state` | 单相机状态 |
| GET | `/cameras/{sn}/stream.mjpeg` | **MJPEG 回退**（WebCodecs 不可用时） |
| GET | `/cameras/{sn}/stream.mp4` | **fMP4 over WS 的 HTTP 回退**（可选，v2） |
| WS | `/ws` | 遥测 + 位姿 + **H.264 段**（见 §6） |
| GET | `/config` | 配置 + revision（`ETag`） |
| PUT | `/config` | 全量替换，`If-Match` 必填 → 校验 → 写入 → 下发 |
| GET | `/config/history` | 历史列表 |
| POST | `/cameras/{sn}/actions/reset` | 重置相机状态机 |
| POST | `/devices/rescan` | 立即枚举 |
| POST | `/calibration/intrinsics` | `{sn, board: {squares_x, squares_y, size_m, marker_size_m, dict}}` |
| GET | `/calibration/status?sn=` | 进度（帧数、分箱数、提示、camera_info） |
| POST | `/calibration/cancel` | `{sn}` 取消 |
| GET | `/slam/state` | 位姿、模式、协方差 |
| POST | `/slam/actions/reset` / `relocalize` | |
| POST | `/slam/actions/refine_extrinsics` | 启动外参精修 |
| GET | `/slam/map` | 标签地图（转发 `pv/slam/map`） |
| GET | `/config.yaml` | 配置 YAML 文本 |
| POST | `/processes/{name}/{start\|stop\|restart}` | 手动管理子进程 |
| GET | `/events?since=` | 事件环 |

## 6. 预览：H.264 端到端

```
core PreviewPipeline ──Zenoh(Annex-B 段)──► server PreviewBridge ──WS 二进制帧──► 浏览器 WebCodecs
                                                   │
                                                   └──► MJPEG 回退（解码 H.264 → JPEG，仅在客户端请求时）
```

### 6.1 WebSocket 帧

- 文本帧：`{"type":"hello"}`、`{"type":"state",...}`、`{"type":"pose",...}`、`{"type":"event",...}`、`{"type":"preview_info","sn":"...","codec":"avc1.640028","width":1280,"height":960,"fps":30}`。
- 二进制帧（预览）：`[1B sn_len][sn][8B stamp_ns][4B flags(bit0=keyframe, bit1=config)][NAL bytes...]`。客户端按 sn 分流。
- 客户端订阅：`{"type":"subscribe","previews":["DA1234567"],"topics":["state","pose"]}`。server 只转发被订阅的相机（这也是 core 懒加载的触发源：server 对某 sn 有 ≥1 个 WS 订阅者时才订阅该 sn 的 Zenoh topic）。

### 6.2 浏览器解码（WebCodecs）

```js
const decoder = new VideoDecoder({ output: frame => canvas.getContext('2d').drawImage(frame, 0, 0), error: e => ... });
// 收到 config 段（SPS/PPS）时
decoder.configure({ codec: 'avc1.640028', codedWidth: 1280, codedHeight: 960, optimizeForLatency: true });
// 每个 NAL
decoder.decode(new EncodedVideoChunk({ type: keyframe ? 'key' : 'delta', timestamp: stamp_ns / 1000, data: nal }));
```

- 回退链：WebCodecs → mp4box.js + MSE → MJPEG。
- 目标延迟：< 100 ms；WebCodecs 可做到 30–60 ms。
- 多路同时显示：5 台 720p30 解码，Chrome 硬解无压力。

### 6.3 MJPEG 回退

server 用 ffmpeg/libavcodec 解 H.264 → JPEG（仅对请求 `/stream.mjpg` 的客户端、仅该相机），单线程 720p30 解码 < 5 ms。这是兜底，不是主路径。

## 7. WebSocket 协议

服务端 → 客户端：见 §6.1。客户端 → 服务端：`subscribe` / `unsubscribe` / `ping`。
默认 5 Hz 推 state；pose 按配置。

## 8. 网络与安全（用户决定：默认暴露局域网、无 token）

- 默认 bind `0.0.0.0:8080`；`--listen 127.0.0.1` 可收紧。
- **无鉴权**。接受的风险：局域网内任何人可改配置、看视频。缓解：
  - 配置变更有历史（`/config/history`），可回滚；
  - `/api/v1/config` 的 PUT 记录来源 IP 进事件环；
  - 不提供任何文件读写/命令执行接口（地图路径只能是 `config/` 下的相对路径）。
- Zenoh 同样 router 模式对局域网开放，无加密（与 PhotonVision 的 NYFW 行为一致）。
- 若将来需要鉴权，加 `--token`，HTTP 中间件 + WS 握手校验，不影响其他部分。

## 9. 失败处理

| 现象 | 行为 |
|---|---|
| 配置文件损坏 | `*.bak` → 默认配置；页面显示错误 |
| Schema 校验失败 | 422 + 字段级错误 |
| Zenoh 断开 | HTTP 仍可用；重连后重新拉状态 |
| core/slam 未启动 | 页面 `not_ready`，配置仍可编辑 |
| WS 客户端慢 | 丢段不排队（每 sn 一个最新段） |

## 9.1 实现状态（v1）

- 已实现：`ConfigStore`（YAML/JSON 读取、校验、原子写、`.bak`、`history/` 保留 20）、`ZenohBridge`（router 会话、state/pose/discovery 订阅缓存、`pv/server/config/desired` queryable、`pv/ctrl/*` 转发、预览桥按 WS 订阅懒挂载）、`HttpApi`（上表全部端点 + `/ws` 文本帧；二进制预览帧格式见 §6.1）、`ProcessSupervisor`（Windows Job Object / Linux PDEATHSIG，退避重启）。
- v2 预留：MJPEG 回退、`refine_extrinsics`、WS 鉴权。
- 配置文件既可是 YAML 也可是 JSON（JSON 是 YAML 子集），统一经 `libs/platform/yaml_json.h` 转 JSON；core 反拉期望状态与读本地文件走同一条解析。
- 冒烟：server 启动 core → core 反拉配置打开真机 → 120 fps；`PUT /config` 增补 preview 管线 → core 热挂载 h264_qsv 编码器。

## 10. 前端（参考 PhotonVision）

**v1 已实现（`web/`，纯静态、无构建步骤）**：`index.html` + `style.css` + `app.js`（ES module）。server 以 `--web-root` 指定目录（默认 `<cwd>/web`）挂到 `/`。页面：

1. **相机**：设备卡片（已发现 / 已配置、Online/Streaming 徽章）、每相机一张 canvas 跑 **WebCodecs** 预览（`avc1` + avcC 描述，长度前缀 NAL；只有含 IDR 的段作 key 帧）、管线表（fps / 延迟 / 后端）、重置相机、重新枚举。
2. **标定**：ChArUco 参数 → `POST /calibration/intrinsics`（自动把 `calibration` 管线写进配置并下发）→ `GET /calibration/status` 轮询样本数 / 分箱 / camera_info；预览走同一 canvas，叠加层由 core 画进流里。
3. **定位**：位姿 / 标准差 / 计数、重置 / 重定位、俯视 canvas（场地图 tag + 轨迹 + 协方差椭圆）。
4. **配置**：YAML 编辑器（`GET /config.yaml`），保存时按 `text/yaml` PUT（server 同时接受 JSON），`If-Match` 用当前 revision；历史按钮提示从 `config/history/<rev>.yaml` 回滚。

WS：文本帧 `state` / `pose`，二进制帧预览（格式见 §6.1）。server 对每个 WS 会话**独立**投递最新段（`peekPreview` 按 seq 去重），多开页面不会互相抢段；预览桥会把最近一次的 SPS/PPS 前插到每一段，中途加入的订阅者立即可解。

前端不感知 Zenoh，全部 HTTP/WS。细节待后端 API 稳定后再定。

### 10.1 已知坑（预览解码）

- `PvHeader.flags` 里 `kFlagKeyframe = 0x04`（bit 2）；bit 0 是小端标记，每帧都有。按 bit 0 判关键帧会把所有帧当 key，WebCodecs 直接拒绝（"marked as key but wasn't a key frame"）。
- `h264_qsv` 的关键帧请求默认可能产出 **非 IDR** 切片（nal type 1），解码器永远等不到 key 帧。`libs/video` 对 QSV/MF/NVENC 显式设置 `forced_idr=1` + `idr_interval=1`；server 预览桥再按实际 NAL（type 5）重算 keyframe 位。
- WebCodecs 的 `description` 必须是 **avcC**（AVCDecoderConfigurationRecord），不是 Annex-B；chunk 数据用 4 字节长度前缀（`lengthSizeMinusOne=3`）。
