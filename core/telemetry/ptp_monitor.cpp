// PTP 监控：平台实现。Windows 暂无可信接口（决策 #21 待验证）→ 返回 unlocked；
// Linux 读 linuxptp 的 pmc（gPTP 域 0 CURRENT_DATA_SET），失败则 unlocked。
#include "telemetry.h"

#include <array>
#include <cstdlib>
#include <cstdio>
#include <memory>

namespace pv::core
{
    namespace
    {
        std::string execCapture(const char *cmd)
        {
            std::array<char, 512> buf{};
            std::string out;
#ifdef _WIN32
            FILE *p = _popen(cmd, "r");
#else
            FILE *p = popen(cmd, "r");
#endif
            if (!p)
                return out;
            while (fgets(buf.data(), static_cast<int>(buf.size()), p))
                out += buf.data();
#ifdef _WIN32
            _pclose(p);
#else
            pclose(p);
#endif
            return out;
        }

        class NullPtpMonitor final : public IPtpMonitor
        {
        public:
            PtpStatus read() override { return {}; }
            std::string backend() const override { return "none"; }
        };

#if !defined(_WIN32)
        class LinuxPtpMonitor final : public IPtpMonitor
        {
        public:
            PtpStatus read() override
            {
                // pmc -u -b 0 GET CURRENT_DATA_SET → "offsetFromMaster <ns>" / "gmPresent true"
                const std::string out = execCapture("pmc -u -b 0 GET CURRENT_DATA_SET 2>/dev/null");
                PtpStatus s;
                s.source = "linuxptp";
                if (out.find("gmPresent true") != std::string::npos)
                    s.locked = true;
                const size_t pos = out.find("offsetFromMaster ");
                if (pos != std::string::npos)
                    s.offset_us = std::atof(out.c_str() + pos + 16) / 1000.0;
                s.age_s = s.locked ? 0.0 : 1e9;
                return s;
            }
            std::string backend() const override { return "linuxptp"; }
        };
#endif
    } // namespace

    std::unique_ptr<IPtpMonitor> makePtpMonitor()
    {
#if !defined(_WIN32)
        return std::make_unique<LinuxPtpMonitor>();
#else
        return std::make_unique<NullPtpMonitor>();
#endif
    }
} // namespace pv::core
