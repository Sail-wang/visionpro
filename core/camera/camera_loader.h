#pragma once
#ifndef PV_CAMERA_LOADER_H
#define PV_CAMERA_LOADER_H

// ============================================================
// 相机驱动装载：把"海康 SDK 的枚举/打开"与 CoreApp 解耦。
// 有 PV_WITH_HIK 时由 camera_loader_hik.cpp 实现；否则桩实现返回"无驱动"。
// 所有函数只在控制线程调用。
// ============================================================

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core/camera/camera_manager.h"
#include "core/common/status.h"
#include "core/discovery/device_registry.h"

namespace pv::core
{
    // 驱动后端的运行时句柄（MvsRuntime 等）；空 = 不可用
    using DriverRuntime = std::shared_ptr<void>;

    struct DriverBackend
    {
        std::string vendor;
        DriverRuntime runtime;
        // 枚举：返回深拷贝的 DeviceInfo（不再引用 SDK 内存）
        std::function<std::vector<DeviceInfo>(DriverRuntime &, uint64_t now_ns)> enumerate;
        // 创建相机实例（按 SN）
        DriverFactory factory;
        // 用枚举得到的 SDK 指针打开（NativeOpener）
        NativeOpener native_opener;
        // 重新枚举一次并找到 SN 对应的 SDK 指针 → 调用 openNative
        // 由实现层缓存"最近一次枚举结果"，open 时按 SN 查
        bool available() const { return static_cast<bool>(factory); }
    };

    // 按可用性装载驱动；当前只有 "hik"
    DriverBackend loadDriverBackend(const std::string &vendor, Status *status);
} // namespace pv::core

#endif // PV_CAMERA_LOADER_H
