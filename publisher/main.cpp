#include <stdio.h>
#include <conio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

#include "MvCameraControl.h"
// Windows SDK(Windows.h) 中的 interface 宏与 Zenoh-C++ 的接口定义冲突，必须在包含 SDK 头文件后取消定义
#include "zenoh.hxx"
using namespace zenoh;

// 只包含封装好的工具头文件，彻底隐藏 fastcdr 的细节
#include "sensor_msgs/msg/Image.hpp"
#include "photonvision_msg_utils.h"

// ---- 辅助函数 ----

static void WaitForKeyPress(void)
{
    while (!_kbhit())
        z_sleep_s(10);
    _getch();
}

static const char *PixelTypeToEncoding(MvGvspPixelType t)
{
    switch (t)
    {
    case PixelType_Gvsp_Mono8:
        return "mono8";
    case PixelType_Gvsp_RGB8_Packed:
        return "rgb8";
    case PixelType_Gvsp_BGR8_Packed:
        return "bgr8";
    case PixelType_Gvsp_BayerRG8:
        return "bayer_rggb8";
    case PixelType_Gvsp_BayerBG8:
        return "bayer_bggr8";
    case PixelType_Gvsp_BayerGR8:
        return "bayer_grbg8";
    case PixelType_Gvsp_BayerGB8:
        return "bayer_gbrg8";
    default:
        return "unknown";
    }
}

static bool PrintDeviceInfo(MV_CC_DEVICE_INFO *p)
{
    if (!p)
        return false;
    if (p->nTLayerType == MV_USB_DEVICE)
    {
        printf("Name: %s  SN: %s  DevNum: %d\n",
               p->SpecialInfo.stUsb3VInfo.chUserDefinedName,
               p->SpecialInfo.stUsb3VInfo.chSerialNumber,
               p->SpecialInfo.stUsb3VInfo.nDeviceNumber);
    }
    else if (p->nTLayerType == MV_VIR_USB_DEVICE)
    {
        printf("Name: %s  SN: %s  DevNum: %d\n",
               p->SpecialInfo.stUsb3VInfo.chUserDefinedName,
               p->SpecialInfo.stUsb3VInfo.chSerialNumber,
               p->SpecialInfo.stUsb3VInfo.nDeviceNumber);
    }
    return true;
}

// ---- 图像回调 ----

struct CbContext
{
    Publisher *publisher;
};

static void __stdcall ImageCallback(MV_FRAME_OUT *pstFrame, void *pUser, bool /*bAutoFree*/)
{
    CbContext *ctx = static_cast<CbContext *>(pUser);
    const MV_FRAME_OUT_INFO_EX &fi = pstFrame->stFrameInfo;

    printf("\rFrame[%u] %ux%u", fi.nFrameNum, fi.nExtendWidth, fi.nExtendHeight);

    sensor_msgs::msg::Image msg;
    uint64_t dev_ts_ns = ((uint64_t)fi.nDevTimeStampHigh << 32) | fi.nDevTimeStampLow;
    if (dev_ts_ns == 0)
        dev_ts_ns = (uint64_t)fi.nHostTimeStamp * 1000ULL; // 虚拟设备回退：微妙 -> 纳秒

    msg.header().stamp().sec((int32_t)(dev_ts_ns / 1000000000ULL));
    msg.header().stamp().nanosec((uint32_t)(dev_ts_ns % 1000000000ULL));
    msg.header().frame_id("camera_0");
    msg.height(fi.nExtendHeight);
    msg.width(fi.nExtendWidth);
    msg.encoding(PixelTypeToEncoding(fi.enPixelType));
    msg.is_bigendian(0);
    msg.step((msg.height() > 0) ? fi.nFrameLen / msg.height() : 0);
    msg.data(std::vector<uint8_t>(pstFrame->pBufAddr, pstFrame->pBufAddr + fi.nFrameLen));

    Bytes z_bytes(photonvision::serialize_msg(msg));
    ctx->publisher->put(std::move(z_bytes));
    // bAutoFree=true
}

// ---- main ----

int main()
{
    int nRet = MV_OK;
    void *handle = nullptr;
    bool z_session_opened = false;
    bool z_pub_declared = false;

    do
    {
        nRet = MV_CC_Initialize();
        if (nRet != MV_OK)
        {
            printf("Initialize SDK fail! [0x%x]\n", nRet);
            break;
        }

        MV_CC_DEVICE_INFO_LIST devList;
        memset(&devList, 0, sizeof(devList));
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &devList);
        if (nRet != MV_OK)
        {
            printf("Enum Devices fail! [0x%x]\n", nRet);
            break;
        }

        if (devList.nDeviceNum == 0)
        {
            printf("Find No Devices!\n");
            break;
        }

        for (unsigned int i = 0; i < devList.nDeviceNum; i++)
        {
            printf("[%u] ", i);
            PrintDeviceInfo(devList.pDeviceInfo[i]);
        }

        printf("Select camera index (0-%u): ", devList.nDeviceNum - 1);
        unsigned int idx = 0;
        scanf_s("%u", &idx);
        if (idx >= devList.nDeviceNum)
        {
            printf("Input error!\n");
            break;
        }

        nRet = MV_CC_CreateHandle(&handle, devList.pDeviceInfo[idx]);
        if (nRet != MV_OK)
        {
            printf("Create Handle fail! [0x%x]\n", nRet);
            break;
        }

        nRet = MV_CC_OpenDevice(handle);
        if (nRet != MV_OK)
        {
            printf("Open Device fail! [0x%x]\n", nRet);
            break;
        }

        nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
        if (nRet != MV_OK)
        {
            printf("Set TriggerMode fail! [0x%x]\n", nRet);
            break;
        }

        // Zenoh 初始化
        auto z_cfg = Config::create_default();

        auto z_session = Session::open(std::move(z_cfg));
        z_session_opened = true;

        auto pub_opts = Session::PublisherOptions::create_default();
        pub_opts.congestion_control = Z_CONGESTION_CONTROL_DROP; // 拥塞时丢帧，避免积压
        pub_opts.priority = Z_PRIORITY_REAL_TIME;
        pub_opts.is_express = true; // 禁用批处理，降低延迟
        pub_opts.allowed_destination = Z_LOCALITY_ANY;

        auto z_ke = KeyExpr("camera/image/raw");
        auto z_pub = z_session.declare_publisher(z_ke, std::move(pub_opts));
        z_pub_declared = true;
        printf("Zenoh publisher on 'camera/image/raw'\n");

        // Register callback
        CbContext ctx{&z_pub};
        nRet = MV_CC_RegisterImageCallBackEx2(handle, ImageCallback, &ctx, true);
        if (nRet != MV_OK)
        {
            printf("RegisterImageCallBack fail! [0x%x]\n", nRet);
            break;
        }

        nRet = MV_CC_StartGrabbing(handle);
        if (nRet != MV_OK)
        {
            printf("Start Grabbing fail! [0x%x]\n", nRet);
            break;
        }

        printf("Press any key to stop...\n");
        WaitForKeyPress();

        nRet = MV_CC_StopGrabbing(handle);
        if (nRet != MV_OK)
        {
            printf("Stop Grabbing fail! [0x%x]\n", nRet);
            break;
        }

        MV_CC_CloseDevice(handle);
        MV_CC_DestroyHandle(handle);
        handle = nullptr;
    } while (0);
    if (handle)
        MV_CC_DestroyHandle(handle);

    MV_CC_Finalize();

    printf("\nPress any key to exit.\n");
    WaitForKeyPress();
    return 0;
}
