#pragma once
#ifndef PV_COMMON_STATUS_H
#define PV_COMMON_STATUS_H

// 跨模块返回 Status，不抛异常（异常只允许出现在启动阶段）。
// 热路径内部 try/catch 兜底并计数，绝不让异常穿过线程边界。

#include <string>
#include <utility>

namespace pv
{
    struct Status
    {
        int code = 0; // 0 = 成功；负数沿用 MVS 错误码风格；正数为自定义
        std::string message;

        bool ok() const { return code == 0; }
        static Status Ok() { return {}; }
        static Status error(int c, std::string m) { return {c, std::move(m)}; }
    };

    inline Status makeError(int c, const std::string &m) { return Status::error(c, m); }
} // namespace pv

#endif // PV_COMMON_STATUS_H
