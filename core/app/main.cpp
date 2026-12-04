// photonvision-core：视觉核心进程入口
#include <iostream>

#include "core/app/config.h"
#include "core/app/core_app.h"
#include "libs/platform/platform.h"

int main(int argc, char **argv)
{
    pv::platform::TimerResolution timer;
    const auto opt = pv::core::parseCoreOptions(argc, argv);
    if (opt.config_path.empty() && !opt.standalone && opt.sns.empty())
    {
        // 允许无参数启动：等 server 下发；也可 --standalone --sn <SN> 做单机冒烟
    }
    try
    {
        pv::core::CoreApp app(opt);
        return app.run();
    }
    catch (const std::exception &e)
    {
        std::cerr << "[core] fatal: " << e.what() << std::endl;
        return 1;
    }
}
