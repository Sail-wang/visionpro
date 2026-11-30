#include <cstdio>
#include <conio.h>
#include <string>
#include <vector>

#include "MvCameraControl.h"
// Windows SDK(Windows.h) 中的 interface 宏与 Zenoh-C++ 的接口定义冲突，必须在包含 SDK 头文件后取消定义
#include "zenoh.hxx"
using namespace zenoh;

#include "hikcamare.hpp"

// Zenoh 发布者：交给 hikcamare::HikCamare 之前把 key 与选项补齐
static zenoh::Publisher MakePublisher(zenoh::Session &session, std::string name)
{
    auto opts = Session::PublisherOptions::create_default();
    // opts.congestion_control = Z_CONGESTION_CONTROL_DROP;
    opts.priority = Z_PRIORITY_REAL_TIME;
    // opts.is_express = true;
    // opts.allowed_destination = Z_LOCALITY_ANY;

    const std::string key = "cameras/" + name + "/image/raw";
    printf("  Declaring publisher on '%s'\n", key.c_str());
    return session.declare_publisher(KeyExpr(key), std::move(opts));
}

static std::vector<std::string> ReadSerialNumbers()
{
    std::vector<std::string> sn_list;
    printf("\nEnter camera SN(s), one per line (empty line to finish):\n");
    while (true)
    {
        std::string buf;
        std::getline(std::cin, buf);
        if (buf.empty())
            break;
        sn_list.emplace_back(buf);
    }
    return sn_list;
}

int main()
{
    // ===== 1. 初始化 SDK（RAII：进程退出自动 MV_CC_Finalize）=====
    auto runtime = hikcamare::MvsRuntime::acquire();
    if (!runtime)
    {
        printf("Initialize SDK fail!\n");
        return -1;
    }

    // ===== 2. 枚举设备 =====
    const hikcamare::DeviceList devices;
    if (devices.result() != MV_OK)
    {
        printf("Enum Devices fail! [0x%x]\n", devices.result());
        return -1;
    }
    if (devices.count() == 0)
    {
        printf("Find No Devices!\n");
        return -1;
    }

    printf("=== Found %u device(s) ===\n", devices.count());
    for (unsigned int i = 0; i < devices.count(); i++)
    {
        const MV_CC_DEVICE_INFO *info = devices.at(i);
        printf("[%u] Name: %-16s  SN: %s\n", i, hikcamare::DeviceList::NameOf(info).c_str(),
               hikcamare::DeviceList::SerialOf(info).c_str());
    }

    // ===== 3. 选择相机（按 SN）=====
    const std::vector<std::string> sn_list = ReadSerialNumbers();
    if (sn_list.empty())
    {
        printf("No SN entered, exit.\n");
        return -1;
    }

    // ===== 4. 创建 Zenoh Session =====
    auto z_cfg = Config::create_default();
    // z_cfg.insert_json5("connect/endpoints", R"(["tcp/172.27.31.131:7447"])");

    auto z_session = Session::open(std::move(z_cfg));
    printf("Zenoh session opened.\n");

    // ===== 5. 创建并激活相机 =====
    std::vector<hikcamare::HikCamare> cameras;
    cameras.reserve(sn_list.size());
    for (const std::string &sn : sn_list)
    {
        hikcamare::HikCamare cam(sn);
        const int nRet = cam.activate(devices, [&z_session](std::string name)
                                      {
                                          return MakePublisher(z_session, std::move(name));
                                      });
        if (nRet != MV_OK)
        {
            printf("Failed to activate camera %s [0x%x], skipping.\n", sn.c_str(), nRet);
            continue;
        }
        cameras.emplace_back(std::move(cam));
    }

    if (cameras.empty())
    {
        printf("No camera activated successfully, exit.\n");
        return -1;
    }

    // ===== 6. 开始采集 =====
    for (auto &cam : cameras)
    {
        const int nRet = cam.start();
        if (nRet != MV_OK)
            printf("Start grabbing fail! [0x%x]\n", nRet);
    }
    for (int i = 0; i < 30; i++)
    {
        for (auto &cam : cameras)
            cam.calibrateTimestamp();
        z_sleep_ms(250);
    }
    printf("\n=== All cameras started. Press enter to exit... ===\n");

    while (!_kbhit())
        z_sleep_s(3);
    _getch();

    // ===== 7. 停止并清理（deactivate 幂等，析构还会再兜底一次）=====
    for (auto &cam : cameras)
        cam.deactivate();
    cameras.clear();

    return 0;
}
