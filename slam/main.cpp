// photonvision-slam：SLAM 进程入口
#include <csignal>
#include <iostream>

#include "libs/platform/platform.h"
#include "slam/slam_app.h"

namespace
{
    pv::slam::SlamApp *g_app = nullptr;
    void onSignal(int)
    {
        if (g_app)
            g_app->requestStop();
    }
} // namespace

int main(int argc, char **argv)
{
    pv::platform::TimerResolution timer;
    pv::slam::SlamApp::Options opt;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        auto next = [&](const char *what) -> std::string {
            if (i + 1 < argc)
                return argv[++i];
            std::cerr << "[slam] missing value for " << what << std::endl;
            return {};
        };
        if (a == "--config") opt.config_path = next("--config");
        else if (a == "--zenoh") opt.zenoh_config = next("--zenoh");
        else if (a == "--seconds") opt.seconds = std::atoi(next("--seconds").c_str());
        else if (a == "--standalone") opt.standalone = true;
        else if (a == "--mode") opt.mode = next("--mode");
        else if (a == "--listen") opt.listen = next("--listen");
        else if (a == "--connect") opt.connect = next("--connect");
        else
            std::cerr << "[slam] unknown arg " << a << std::endl;
    }
    try
    {
        pv::slam::SlamApp app(opt);
        g_app = &app;
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        const pv::Status st = app.init();
        if (!st.ok())
        {
            std::cerr << "[slam] init failed: " << st.message << std::endl;
            return 1;
        }
        return app.run();
    }
    catch (const std::exception &e)
    {
        std::cerr << "[slam] fatal: " << e.what() << std::endl;
        return 1;
    }
}
