# idl/

ROS2 风格 IDL，**字段的唯一文档来源**。运行时不编译 CDR；热路径线格式是 `libs/wire` 手写的 `#pragma pack(1)` POD，与 IDL 字段一一对应。

## 目录

- `upstream/`：从 [ros2/common_interfaces](https://github.com/ros2/common_interfaces) 拉取（Apache-2.0，保留许可头），**不提交**，由 `tools/fetch_idl.ps1` / `.sh` 下载到固定 commit。
- `pv_msgs/msg/`：自建消息（`TagObservation` 等），与 `libs/wire/wire.h` 同步修改。

## 规则

- 结构体只追加字段，不删除、不改类型、不改顺序；变长数组消息带 `elem_size`。
- 修改 `pv_msgs/*.idl` 必须同步 `libs/wire` 的 POD 与 `static_assert(sizeof)`，并更新 `tests/unit/wire_test.cpp` 的金标准字节。
- 将来需要 ROS2 互操作时再加独立桥接进程（CDR 只在桥接里链入）。
