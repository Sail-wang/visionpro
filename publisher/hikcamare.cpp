#include "hikcamare.hpp"

#include <cstdio>
#include <chrono>
// #define NDEBUG
// zenoh 完整头文件只在此 .cpp 中包含，不会传染给其他编译单元
#include <zenoh.hxx>

#include "MvCameraControl.h"
#include "sensor_msgs/msg/Image.hpp"
#include "photonvision_msg_utils.h"

using namespace zenoh;

namespace hikcamare
{
    // ---- 析构函数（必须在此定义，因为 unique_ptr 的析构需要完整类型）----

    HikCamare::~HikCamare()
    {
        deactive();
    }

    // ---- 工具函数 ----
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

    // ---- 图像回调函数 ----
    static void ImageCallback(MV_FRAME_OUT *pstFrame, void *pUser, bool /*bAutoFree*/)
    {
        auto *ctx = static_cast<CbContext *>(pUser);
        const MV_FRAME_OUT_INFO_EX &fi = pstFrame->stFrameInfo;

#ifndef NDEBUG
        printf("\rFrame[%u] %ux%u", fi.nFrameNum, fi.nExtendWidth, fi.nExtendHeight);
#endif

        sensor_msgs::msg::Image msg;
        // 设备时间戳为 tick，乘以 increment 得到纳秒，再加 offset 转为 Unix 时间戳
        uint64_t dev_ts_ns = ((uint64_t)fi.nDevTimeStampHigh << 32) | fi.nDevTimeStampLow + ctx->timeoffset_ns;

        msg.header().stamp().sec((int32_t)(dev_ts_ns / ctx->timestamp_increment_ns));
        msg.header().stamp().nanosec((uint32_t)(dev_ts_ns % ctx->timestamp_increment_ns));
        msg.header().frame_id(ctx->cam_name);
        msg.height(fi.nExtendHeight);
        msg.width(fi.nExtendWidth);
        msg.encoding(PixelTypeToEncoding(fi.enPixelType));
        msg.is_bigendian(0);
        msg.step((msg.height() > 0) ? fi.nFrameLen / msg.height() : 0);
        msg.data(std::vector<uint8_t>(pstFrame->pBufAddr, pstFrame->pBufAddr + fi.nFrameLen));

        Bytes z_bytes(photonvision::serialize_msg(msg));
        ctx->publisher->put(std::move(z_bytes));
    }

    // ---- 激活设备 ----
    int HikCamare::active(const MV_CC_DEVICE_INFO_LIST &devList,
                          std::function<zenoh::Publisher(std::string)> getPublisher)
    {
        int nRet = MV_OK;

        if (devList.nDeviceNum == 0)
        {
#ifndef NDEBUG
            printf("Find No Devices!\n");
#endif
            return MV_E_GC_GENERIC;
        }

        int idx = -1;
        for (unsigned int i = 0; i < devList.nDeviceNum; i++)
        {
            if (sn_code == (reinterpret_cast<char *>(devList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber)))
            {
                idx = i;
                break;
            }
        }

        if (idx == -1)
        {
#ifndef NDEBUG
            printf("Device %s not find\n", sn_code.c_str());
#endif
            return MV_E_GC_GENERIC;
        }

        nRet = MV_CC_CreateHandle(&handle, devList.pDeviceInfo[idx]);
        cam_name = reinterpret_cast<char *>(devList.pDeviceInfo[idx]->SpecialInfo.stUsb3VInfo.chUserDefinedName);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Create Handle fail! %s [0x%x]\n", sn_code.c_str(), nRet);
#endif
            return nRet;
        }
        state = 0x01; // 已创建句柄

        nRet = MV_CC_OpenDevice(handle);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Open Device fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }
        state |= 0x02; // 已打开设备

        // 设置为连续采集模式（关闭触发），否则 StartGrabbing 会失败
        nRet = MV_CC_SetEnumValue(handle, "TriggerMode", 0);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Set TriggerMode fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }

        // 1. 读取 DeviceTimestampIncrement（每个 tick 对应的纳秒数）
        MVCC_INTVALUE_EX stIntValue = {0};
        nRet = MV_CC_GetIntValueEx(handle, "DeviceTimestampIncrement", &stIntValue);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Get DeviceTimestampIncrement fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }
        timestamp_increment_ns = stIntValue.nCurValue;
#ifndef NDEBUG
        printf("DeviceTimestampIncrement = %llu ns/tick\n", timestamp_increment_ns);
#endif

        // 2. 发送锁存命令 + 立即抓取系统 Unix 时间
        nRet = MV_CC_SetCommandValue(handle, "DeviceTimestampLatch");
        uint64_t nSysLatchNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                   std::chrono::system_clock().now().time_since_epoch())
                                   .count();

        // 3. 读取锁存的设备 ns 值并计算偏移量
        if (nRet | MV_CC_GetIntValueEx(handle, "DeviceTimestampLatchValue", &stIntValue) != MV_OK)
        {
            return nRet;
        }
        timeoffset_ns = nSysLatchNs - stIntValue.nCurValue;

        publisher = std::make_unique<zenoh::Publisher>(getPublisher(cam_name.length() > 0 ? cam_name : sn_code));

        // 堆分配 CbContext，生命周期与 HikCamare 对象绑定，避免栈上悬空指针
        cb_ctx_ = std::make_unique<CbContext>(CbContext{publisher.get(), cam_name, timestamp_increment_ns, timeoffset_ns});
        nRet = MV_CC_RegisterImageCallBackEx2(handle, ImageCallback, cb_ctx_.get(), true);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("RegisterImageCallBack fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }

        return MV_OK;
    }

    // ---- 开始采集 ----
    int HikCamare::start()
    {
        int nRet = MV_OK;
        // 开始采集
        nRet = MV_CC_StartGrabbing(handle);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Start Grabbing fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }
        state |= 0x04; // 已开始采集

        return MV_OK;
    }

    // ---- 停止采集 ----
    int HikCamare::stop()
    {
        if (~state >> 2)
            return MV_OK;

        int nRet = MV_CC_StopGrabbing(handle);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Stop Grabbing fail! [0x%x]\n", nRet);
#endif
        }
        state &= 0x03; // 已打开设备，但未采集
        return nRet;
    }

    // ---- 关闭设备 ----
    int HikCamare::deactive()
    {
        if (~state & 0x03)
            return MV_OK;

        stop();

        int nRet = MV_CC_CloseDevice(handle);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Close Device fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }
        state &= 0x01; // 已创建句柄，但未打开设备

        nRet = MV_CC_DestroyHandle(handle);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Destroy Handle fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }
        state = 0x00; // 已销毁句柄

        if (publisher)
            publisher->delete_resource();

        handle = nullptr;

        return MV_OK;
    }

    // ---- 调试：打印 GenICam XML ----
    void HikCamare::debug() const
    {
        if (!handle)
        {
            printf("debug: handle is null\n");
            return;
        }
        unsigned char xml[4096]{};
        unsigned int len = 0;
        int nRet = MV_XML_GetGenICamXML(handle, xml, sizeof(xml), &len);
        if (nRet == MV_OK)
            printf("%.*s\n", len, xml);
        else
            printf("MV_XML_GetGenICamXML fail! [0x%x]\n", nRet);
    }

} // namespace hikcamare
