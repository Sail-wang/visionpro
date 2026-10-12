#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <conio.h>
#include <string>
#include <vector>

#include "MvCameraControl.h"
// Windows SDK(Windows.h) 中的 interface 宏与 Zenoh-C++ 的接口定义冲突，必须在包含 SDK 头文件后取消定义
#include "zenoh.hxx"
using namespace zenoh;

#include "hikcamare.hpp"

// ---- 辅助函数 ----

static void WaitForKeyPress(void)
{
    while (!_kbhit())
        z_sleep_s(3);
    _getch();
}

static bool PrintDeviceInfo(const MV_CC_DEVICE_INFO *p)
{
    if (!p)
        return false;
    if (p->nTLayerType == MV_USB_DEVICE || p->nTLayerType == MV_VIR_USB_DEVICE)
    {
        printf("Name: %-16s  SN: %s\n",
               p->SpecialInfo.stUsb3VInfo.chUserDefinedName,
               p->SpecialInfo.stUsb3VInfo.chSerialNumber);
    }
    return true;
}

// ---- main ----

int main()
{
    int nRet = MV_OK;

    // ===== 1. 初始化 SDK =====
    nRet = MV_CC_Initialize();
    if (nRet != MV_OK)
    {
        printf("Initialize SDK fail! [0x%x]\n", nRet);
        return -1;
    }

    // ===== 2. 枚举设备 =====
    MV_CC_DEVICE_INFO_LIST devList;
    memset(&devList, 0, sizeof(devList));
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &devList);
    if (nRet != MV_OK)
    {
        printf("Enum Devices fail! [0x%x]\n", nRet);
        MV_CC_Finalize();
        return -1;
    }

    if (devList.nDeviceNum == 0)
    {
        printf("Find No Devices!\n");
        MV_CC_Finalize();
        return -1;
    }

    printf("=== Found %u device(s) ===\n", devList.nDeviceNum);
    for (unsigned int i = 0; i < devList.nDeviceNum; i++)
    {
        printf("[%u] ", i);
        PrintDeviceInfo(devList.pDeviceInfo[i]);
    }

    // ===== 3. 选择相机（按 SN）=====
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

    if (sn_list.empty())
    {
        printf("No SN entered, exit.\n");
        MV_CC_Finalize();
        return -1;
    }

    // ===== 4. 创建 Zenoh Session =====
    auto z_cfg = Config::create_default();
    z_cfg.insert_json5("connect/endpoints", R"(["tcp/172.27.31.131:7447"])");

    auto z_session = Session::open(std::move(z_cfg));
    printf("Zenoh session opened.\n");

    // ===== 5. Publisher 工厂 =====
    auto getPublisher = [&z_session](std::string name) -> zenoh::Publisher
    {
        auto opts = Session::PublisherOptions::create_default();
        // opts.congestion_control = Z_CONGESTION_CONTROL_DROP;
        opts.priority = Z_PRIORITY_REAL_TIME;
        // opts.is_express = true;
        // opts.allowed_destination = Z_LOCALITY_ANY;

        std::string key = "cameras/" + name + "/image/raw";
        printf("  Declaring publisher on '%s'\n", key.c_str());
        return z_session.declare_publisher(KeyExpr(key), std::move(opts));
    };

    // ===== 6. 创建并激活相机 =====
    std::vector<hikcamare::HikCamare> cameras;
    cameras.reserve(sn_list.size());

    for (const auto &sn : sn_list)
    {
        hikcamare::HikCamare cam(sn);
        nRet = cam.active(devList, getPublisher);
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
        MV_CC_Finalize();
        return -1;
    }

    // ===== 7. 开始采集 =====
    for (auto &cam : cameras)
    {
        nRet = cam.start();
        if (nRet != MV_OK)
        {
            printf("Start grabbing fail! [0x%x]\n", nRet);
        }
    }

    printf("\n=== All cameras started. Press enter to exit... ===\n");

    std::getline(std::cin, std::string{}); // 等待用户按回车键
    // ===== 8. 停止并清理 =====
    for (auto &cam : cameras)
    {
        cam.deactive();
    }
    cameras.clear();

    MV_CC_Finalize();
    return 0;
}
