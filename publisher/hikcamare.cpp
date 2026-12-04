#include "hikcamare.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

// #define NDEBUG
// zenoh 完整头文件只在此 .cpp 中包含，不会传染给其他编译单元
#include <zenoh.hxx>

#include "sensor_msgs/msg/Image.hpp"
#include "sensor_msgs/msg/CameraInfo.hpp"
#include "photonvision_msg_utils.h"

using namespace zenoh;

namespace hikcamare
{
    namespace
    {
        // 关设备前等待 Zenoh 归还在途图像缓存的最长时间
        constexpr int kFrameDrainTimeoutMs = 2000;
        // 停止取流后等待「正在执行的回调」退出的最长时间
        constexpr int kCallbackExitTimeoutMs = 2000;

        // 设备信息里的定长字符串字段（不保证有终止符），安全转 std::string
        std::string FixedString(const unsigned char *field, size_t max_len)
        {
            size_t len = 0;
            while (len < max_len && field[len] != 0)
                ++len;
            return std::string(reinterpret_cast<const char *>(field), len);
        }

        // 设备时间戳单位的解析：DeviceTimestampIncrement 在不同机型上语义不一致
        // （多数机型是 ns/tick，部分机型返回的是 tick 频率 Hz），
        // 因此用「DeviceTimestamp / DeviceUptime」的设备侧比值做判据，uptime 太短时退回按量级判断。
        int ResolveNsPerTick(void *handle, uint64_t reported, double &ns_per_tick)
        {
            ns_per_tick = 0.0;
            if (!handle)
                return MV_E_GC_GENERIC;

            MVCC_INTVALUE_EX uptime{};
            MVCC_INTVALUE_EX stamp{};
            if (MV_CC_GetIntValueEx(handle, "DeviceUptime", &uptime) == MV_OK &&
                MV_CC_GetIntValueEx(handle, "DeviceTimestamp", &stamp) == MV_OK &&
                uptime.nCurValue >= 60 && stamp.nCurValue > 0)
            {
                const double ticks_per_s = static_cast<double>(stamp.nCurValue) /
                                           static_cast<double>(uptime.nCurValue);
                const double from_freq = 1e9 / ticks_per_s; // ns/tick
                const auto near = [](double a, double b) { return std::fabs(a - b) / b < 0.05; };
                if (reported > 0)
                {
                    const double as_hz = 1e9 / static_cast<double>(reported);
                    if (near(as_hz, from_freq))
                    {
                        ns_per_tick = as_hz;
                        return MV_OK;
                    }
                    if (near(static_cast<double>(reported), from_freq))
                    {
                        ns_per_tick = static_cast<double>(reported);
                        return MV_OK;
                    }
                }
                ns_per_tick = from_freq;
                return MV_OK;
            }

            // uptime 不足（刚上电）时按量级判断：tick 周期不会超过 1 µs
            if (reported > 0)
            {
                ns_per_tick = (reported > 1000) ? 1e9 / static_cast<double>(reported)
                                                : static_cast<double>(reported);
                return MV_OK;
            }
            return MV_E_GC_GENERIC;
        }

        const char *PixelTypeToEncoding(MvGvspPixelType pixel_type)
        {
            switch (pixel_type)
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
    } // namespace

    // ============================================================
    // 第 0 层：MVS SDK 运行时
    // ============================================================

    MvsRuntime::~MvsRuntime()
    {
        MV_CC_Finalize();
    }

    std::shared_ptr<MvsRuntime> MvsRuntime::acquire()
    {
        // weak 引用：所有持有者都释放后允许重新初始化，避免"用完即废"的进程内单例
        static std::mutex mtx;
        static std::weak_ptr<MvsRuntime> cached;

        std::lock_guard<std::mutex> lk(mtx);
        if (std::shared_ptr<MvsRuntime> alive = cached.lock())
            return alive;

        if (MV_CC_Initialize() != MV_OK)
            return nullptr;

        std::shared_ptr<MvsRuntime> runtime(new MvsRuntime());
        cached = runtime;
        return runtime;
    }

    // ============================================================
    // 第 1 层：设备列表
    // ============================================================

    DeviceList::DeviceList(unsigned int transport)
    {
        std::memset(&list_, 0, sizeof(list_));
        result_ = MV_CC_EnumDevices(transport, &list_);
    }

    std::string DeviceList::SerialOf(const MV_CC_DEVICE_INFO *info)
    {
        if (!info)
            return {};
        if (info->nTLayerType & (MV_USB_DEVICE | MV_VIR_USB_DEVICE))
            return FixedString(info->SpecialInfo.stUsb3VInfo.chSerialNumber,
                               sizeof(info->SpecialInfo.stUsb3VInfo.chSerialNumber));
        if (info->nTLayerType & (MV_GIGE_DEVICE | MV_VIR_GIGE_DEVICE))
            return FixedString(info->SpecialInfo.stGigEInfo.chSerialNumber,
                               sizeof(info->SpecialInfo.stGigEInfo.chSerialNumber));
        return {};
    }

    std::string DeviceList::NameOf(const MV_CC_DEVICE_INFO *info)
    {
        if (!info)
            return {};
        if (info->nTLayerType & (MV_USB_DEVICE | MV_VIR_USB_DEVICE))
            return FixedString(info->SpecialInfo.stUsb3VInfo.chUserDefinedName,
                               sizeof(info->SpecialInfo.stUsb3VInfo.chUserDefinedName));
        if (info->nTLayerType & (MV_GIGE_DEVICE | MV_VIR_GIGE_DEVICE))
            return FixedString(info->SpecialInfo.stGigEInfo.chUserDefinedName,
                               sizeof(info->SpecialInfo.stGigEInfo.chUserDefinedName));
        return {};
    }

    const MV_CC_DEVICE_INFO *DeviceList::at(unsigned int index) const
    {
        if (index >= list_.nDeviceNum)
            return nullptr;
        return list_.pDeviceInfo[index];
    }

    const MV_CC_DEVICE_INFO *DeviceList::findBySerial(const std::string &sn) const
    {
        for (unsigned int i = 0; i < list_.nDeviceNum; ++i)
        {
            if (SerialOf(list_.pDeviceInfo[i]) == sn)
                return list_.pDeviceInfo[i];
        }
        return nullptr;
    }

    // ============================================================
    // 第 2 层：设备会话
    // ============================================================

    DeviceSession::~DeviceSession()
    {
        close();
    }

    int DeviceSession::open(const MV_CC_DEVICE_INFO *info)
    {
        if (isOpen())
            return MV_OK; // 幂等
        if (!info)
            return MV_E_GC_GENERIC;

        int nRet = MV_CC_CreateHandle(&handle_, info);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Create Handle fail! %s [0x%x]\n", DeviceList::SerialOf(info).c_str(), nRet);
#endif
            handle_ = nullptr;
            return nRet;
        }
        user_name_ = DeviceList::NameOf(info);

        nRet = MV_CC_OpenDevice(handle_);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Open Device fail! [0x%x]\n", nRet);
#endif
            close(); // 回滚：句柄不留给调用者处理
            return nRet;
        }

        return MV_OK;
    }

    void DeviceSession::close()
    {
        if (!handle_)
            return;

        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (in_flight_ != 0)
            {
                // 还有 payload 引用 SDK 图像缓存：此时关设备会释放这些内存，
                // 而 Zenoh 传输线程稍后仍会按这些指针取数据（悬空）。
                // 由调用方保证本函数只在取流停止且帧归还后才被调用。
#ifndef NDEBUG
                printf("Close Device skipped: %zu frame(s) still held by Zenoh\n", in_flight_);
#endif
                return;
            }
        }

        int nRet = MV_CC_CloseDevice(handle_);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Close Device fail! [0x%x]\n", nRet);
#endif
        }

        nRet = MV_CC_DestroyHandle(handle_);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Destroy Handle fail! [0x%x]\n", nRet);
#endif
        }

        handle_ = nullptr;
    }

    int DeviceSession::setEnumUInt(const char *feature, unsigned int value) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        return MV_CC_SetEnumValue(handle_, feature, value);
    }

    int DeviceSession::getIntValue(const char *feature, uint64_t &out) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;

        MVCC_INTVALUE_EX value = {0};
        const int nRet = MV_CC_GetIntValueEx(handle_, feature, &value);
        if (nRet == MV_OK)
            out = value.nCurValue;
        return nRet;
    }

    int DeviceSession::latchTimestamp(uint64_t &unix_ns, uint64_t &device_ticks) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;

        // 1. 发送锁存命令（让相机定格当前时间戳）
        const int nRet = MV_CC_SetCommandValue(handle_, "DeviceTimestampLatch");
        // 2. 立即抓取电脑的 Unix 系统时间（纳秒），必须用 system_clock（非 steady_clock）
        unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("DeviceTimestampLatch fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }

        // 3. 读取锁存住的相机硬件时间戳数值
        const int nRet2 = getIntValue("DeviceTimestamp", device_ticks);
#ifndef NDEBUG
        if (nRet2 != MV_OK)
            printf("DeviceTimestamp fail! [0x%x]\n", nRet2);
#endif
        return nRet2;
    }

    int DeviceSession::dumpGenICamXml() const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;

        unsigned char xml[4096]{};
        unsigned int len = 0;
        const int nRet = MV_XML_GetGenICamXML(handle_, xml, sizeof(xml), &len);
        if (nRet == MV_OK)
            printf("%.*s\n", len, xml);
        return nRet;
    }

    void DeviceSession::holdFrame()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        ++in_flight_;
    }

    void DeviceSession::releaseFrame(MV_FRAME_OUT frame)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (in_flight_ > 0)
            --in_flight_;

        if (handle_)
        {
            const int nRet = MV_CC_FreeImageBuffer(handle_, &frame);
#ifndef NDEBUG
            if (nRet != MV_OK)
                printf("FreeImageBuffer fail! [0x%x]\n", nRet);
#endif
        }

        cv_.notify_all();
    }

    size_t DeviceSession::framesInFlight() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return in_flight_;
    }

    bool DeviceSession::waitFramesIdle(std::chrono::milliseconds timeout) const
    {
        std::unique_lock<std::mutex> lk(mtx_);
        return cv_.wait_for(lk, timeout, [this] { return in_flight_ == 0; });
    }

    // ============================================================
    // 第 3 层：取流会话
    // ============================================================

    // SDK 只持有裸指针（pUser），因此上下文用 shared_ptr 自持（self 成环），
    // detach() 确认回调退出后才断开环，保证 SDK 永远不会拿到悬空指针。
    struct Grabber::CallbackContext
    {
        FrameHandler handler;                             // 发布处理器
        std::function<void(MV_FRAME_OUT *)> releaseFrame; // 停止取流期间到达的帧：不再发布，但要归还
        std::atomic<bool> publishing{false};              // 发布闸门
        std::shared_ptr<CallbackContext> self;
        std::atomic<bool> in_callback{false};
    };

    void __stdcall Grabber::Trampoline(MV_FRAME_OUT *frame, void *user, bool /*auto_free*/)
    {
        auto *ctx = static_cast<CallbackContext *>(user);
        ctx->in_callback.store(true);
        try
        {
            if (ctx->publishing.load())
                ctx->handler(frame);
            else
                ctx->releaseFrame(frame); // 停止取流期间：直接归还，避免 SDK 缓存节点被占住
        }
        catch (const std::exception &e)
        {
#ifndef NDEBUG
            printf("Frame handler fail: %s\n", e.what());
#endif
        }
        ctx->in_callback.store(false);
    }

    Grabber::~Grabber()
    {
        detach();
    }

    int Grabber::attach(std::shared_ptr<DeviceSession> device, FrameHandler handler, unsigned int buffer_nodes)
    {
        detach(); // 幂等：先回到无上下文状态

        if (!device || !device->isOpen())
            return MV_E_GC_GENERIC;

        void *const handle = device->nativeHandle();

        // 回调取图时图像缓存要在发布完之后才归还，节点数必须够用（默认只有 1 个）
        int nRet = MV_CC_SetImageNodeNum(handle, buffer_nodes);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("SetImageNodeNum fail! [0x%x]\n", nRet);
#endif
            return nRet;
        }

        auto ctx = std::make_shared<CallbackContext>();
        ctx->handler = std::move(handler);
        // 上下文强引用设备：只要回调可能被调用，设备会话就一定存活
        ctx->releaseFrame = [device](MV_FRAME_OUT *frame) { device->releaseFrame(*frame); };
        ctx->self = ctx; // 自持，直到 detach() 确认回调已退出

        // bAutoFree=false：回调返回后 SDK 不回收图像缓存，由处理器归还（零拷贝的前提）
        nRet = MV_CC_RegisterImageCallBackEx2(handle, &Grabber::Trampoline, ctx.get(), false);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("RegisterImageCallBack fail! [0x%x]\n", nRet);
#endif
            ctx->self.reset(); // 注册失败，直接断开自持
            return nRet;
        }

        device_ = std::move(device);
        ctx_ = std::move(ctx);
        handle_ = handle;
        return MV_OK;
    }

    int Grabber::startGrabbing()
    {
        if (!ctx_ || !handle_)
            return MV_E_GC_GENERIC; // 尚未 attach
        if (grabbing_)
            return MV_OK;

        ctx_->publishing.store(true); // 先开闸门，避免启动瞬间丢帧
        const int nRet = MV_CC_StartGrabbing(handle_);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Start Grabbing fail! [0x%x]\n", nRet);
#endif
            ctx_->publishing.store(false);
            return nRet;
        }
        grabbing_ = true;
        return MV_OK;
    }

    int Grabber::stopGrabbing()
    {
        if (!grabbing_ || !handle_)
            return MV_OK; // 幂等

        // 先关闭发布闸门：之后到达的帧直接归还。等所有借给 Zenoh 的帧归还后再停流，原因是
        // MVS 要求 FreeImageBuffer 在取流期间调用（停流后 SDK 已回收缓存池，会返回 MV_E_CALLORDER），
        // 而且停流后若仍有 payload 在读这些内存，紧接着重启取流就会出现数据竞争。
        if (ctx_)
            ctx_->publishing.store(false);
        if (device_)
            device_->waitFramesIdle(std::chrono::milliseconds(kFrameDrainTimeoutMs));

        grabbing_ = false;
        const int nRet = MV_CC_StopGrabbing(handle_);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Stop Grabbing fail! [0x%x]\n", nRet);
#endif
        }
        return nRet;
    }

    void Grabber::detach()
    {
        if (!ctx_)
            return; // 幂等

        stopGrabbing();

        // 等正在执行的回调退出后才能释放上下文
        for (int waited = 0; waited < kCallbackExitTimeoutMs && ctx_->in_callback.load(); waited += 10)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));

        if (ctx_->in_callback.load())
        {
            // 宁可让上下文继续自持（少量内存），也不能释放正在被 SDK 使用的对象
#ifndef NDEBUG
            printf("Callback still running, keep context alive\n");
#endif
        }
        else
        {
            ctx_->self.reset(); // 断开自持环
        }

        ctx_.reset();
        device_.reset();
        handle_ = nullptr;
    }

    // ============================================================
    // 第 4 层：相机门面
    // ============================================================

    // zenoh::Publisher 的 RAII 包装：析构时撤销资源（会话可能已关闭，因此不让异常抛出）
    class PublisherHandle
    {
    public:
        explicit PublisherHandle(zenoh::Publisher &&publisher) : publisher_(std::move(publisher)) {}
        ~PublisherHandle()
        {
            ZResult err = Z_OK;
            publisher_.delete_resource(zenoh::Publisher::DeleteOptions::create_default(), &err);
#ifndef NDEBUG
            if (err != Z_OK)
                printf("delete_resource fail! [%d]\n", (int)err);
#endif
        }
        PublisherHandle(const PublisherHandle &) = delete;
        PublisherHandle &operator=(const PublisherHandle &) = delete;

        void put(Bytes &&payload) const { publisher_.put(std::move(payload)); }

    private:
        zenoh::Publisher publisher_;
    };

    // 设备 tick -> Unix 纳秒映射。标定结果放在共享对象里：
    // 回调线程原子地读到一致的一组参数，标定线程整体替换。
    class TimestampState
    {
    public:
        void setNsPerTick(double ns_per_tick)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            ns_per_tick_ = ns_per_tick;
        }
        void setOffset(uint64_t offset_ns)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            offset_ns_ = offset_ns;
        }
        uint64_t toUnixNs(uint64_t device_ticks) const
        {
            std::lock_guard<std::mutex> lk(mtx_);
            return static_cast<uint64_t>(static_cast<double>(device_ticks) * ns_per_tick_) + offset_ns_;
        }

    private:
        mutable std::mutex mtx_;
        double ns_per_tick_ = 0.0; // DeviceTimestamp 一个 tick 对应的纳秒数
        uint64_t offset_ns_ = 0;   // Unix 纳秒偏移量
    };

    // 图像数据零拷贝交给 Zenoh：Bytes 直接引用 SDK 内部图像缓存，
    // payload 释放（可能在任何 Zenoh 线程）时通过 DeviceSession 归还给 SDK。
    // 捕获的是 shared_ptr，因此回调晚于相机对象退出也是安全的。
    static void PublishFrame(const std::shared_ptr<DeviceSession> &device,
                             const std::shared_ptr<PublisherHandle> &publisher,
                             const std::shared_ptr<TimestampState> &clock,
                             const std::string &frame_id,
                             MV_FRAME_OUT *frame)
    {
        const MV_FRAME_OUT_INFO_EX &fi = frame->stFrameInfo;

        // 空帧也占着 SDK 缓存节点，必须归还
        if (frame->pBufAddr == nullptr || fi.nFrameLen == 0)
        {
            device->releaseFrame(*frame);
            return;
        }

        std_msgs::msg::Header header;
        const uint64_t device_ticks = ((uint64_t)fi.nDevTimeStampHigh << 32) | fi.nDevTimeStampLow;
        const uint64_t dev_ts_ns = clock->toUnixNs(device_ticks);

#ifdef NDEBUG
        printf("\rFrame[%u] %ux%u", fi.nFrameNum, fi.nExtendWidth, fi.nExtendHeight);
#endif

        header.stamp().sec((int32_t)(dev_ts_ns / 1000000000ULL));
        header.stamp().nanosec((uint32_t)(dev_ts_ns % 1000000000ULL));
        header.frame_id(frame_id);

        sensor_msgs::msg::Image msg;
        msg.header(header);
        msg.height(fi.nExtendHeight);
        msg.width(fi.nExtendWidth);
        msg.encoding(PixelTypeToEncoding(fi.enPixelType));
        msg.is_bigendian(0);
        msg.step((msg.height() > 0) ? fi.nFrameLen / msg.height() : 0);

        // 只序列化头部（data 留空，长度字段单独写入），图像数据作为独立分片，不产生整帧拷贝
        std::vector<uint8_t> prefix = photonvision::serialize_msg_prefix(msg, fi.nFrameLen);

        sensor_msgs::msg::CameraInfo cam_info;
        cam_info.header(header);
        cam_info.height(fi.nExtendHeight);
        cam_info.width(fi.nExtendWidth);

        Bytes::Writer writer;
        writer.append(Bytes(std::move(prefix)));

        device->holdFrame();
        // 借用 SDK 图像缓存；payload 强引用 device，因此归还前设备不会被关闭
        writer.append(Bytes(frame->pBufAddr, fi.nFrameLen,
                            [device, out = *frame](uint8_t *)
                            {
                                device->releaseFrame(out);
                            }));

        publisher->put(std::move(writer).finish());
        publisher->put(photonvision::serialize_msg(cam_info));
    }

    // 门面实现细节：设备会话、发布者、取流会话、时标映射，全部用智能指针持有
    struct HikCamare::Impl
    {
        std::shared_ptr<DeviceSession> device;
        std::shared_ptr<PublisherHandle> publisher;
        std::shared_ptr<TimestampState> clock = std::make_shared<TimestampState>();
        std::unique_ptr<Grabber> grabber; // 最后声明：先于发布会话销毁

        bool active() const { return device && device->isOpen(); }
    };

    HikCamare::HikCamare() : impl_(std::make_unique<Impl>()) {}

    HikCamare::HikCamare(std::string sn_code) : impl_(std::make_unique<Impl>()), sn_code_(std::move(sn_code)) {}

    HikCamare::~HikCamare()
    {
        deactivate();
    }

    HikCamare::HikCamare(HikCamare &&other) noexcept
        : impl_(std::move(other.impl_)), sn_code_(std::move(other.sn_code_)), cam_name_(std::move(other.cam_name_))
    {
        other.impl_ = std::make_unique<Impl>(); // 保持 impl_ 永不为空的不变量
    }

    HikCamare &HikCamare::operator=(HikCamare &&other) noexcept
    {
        if (this != &other)
        {
            deactivate();
            impl_ = std::move(other.impl_);
            sn_code_ = std::move(other.sn_code_);
            cam_name_ = std::move(other.cam_name_);
            other.impl_ = std::make_unique<Impl>();
        }
        return *this;
    }

    int HikCamare::activate(const DeviceList &devices, const PublisherFactory &makePublisher)
    {
        if (impl_->active())
            return MV_OK; // 幂等

        const MV_CC_DEVICE_INFO *info = devices.findBySerial(sn_code_);
        if (!info)
        {
#ifndef NDEBUG
            printf("Device %s not find\n", sn_code_.c_str());
#endif
            return MV_E_GC_GENERIC;
        }

        impl_->device = std::make_shared<DeviceSession>();
        int nRet = impl_->device->open(info);
        if (nRet != MV_OK)
        {
            impl_->device.reset();
            return nRet;
        }
        cam_name_ = impl_->device->userDefinedName();

        // 设置为连续采集模式（关闭触发），否则 StartGrabbing 会失败 TODO: ???
        nRet = impl_->device->setEnumUInt("TriggerMode", 0);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Set TriggerMode fail! [0x%x]\n", nRet);
#endif
            deactivate();
            return nRet;
        }

        uint64_t reported_increment = 0;
        nRet = impl_->device->getIntValue("DeviceTimestampIncrement", reported_increment);
        if (nRet != MV_OK)
        {
#ifndef NDEBUG
            printf("Get DeviceTimestampIncrement fail! [0x%x]\n", nRet);
#endif
            deactivate();
            return nRet;
        }
        double ns_per_tick = 0.0;
        if (ResolveNsPerTick(impl_->device->nativeHandle(), reported_increment, ns_per_tick) != MV_OK ||
            ns_per_tick <= 0.0)
        {
#ifndef NDEBUG
            printf("Resolve timestamp scale fail!\n");
#endif
            deactivate();
            return MV_E_GC_GENERIC;
        }
        impl_->clock->setNsPerTick(ns_per_tick);
#ifndef NDEBUG
        printf("DeviceTimestampIncrement = %llu (reported), ns/tick = %.6f\n",
               static_cast<unsigned long long>(reported_increment), ns_per_tick);
#endif

        nRet = calibrateTimestamp();
        if (nRet != MV_OK)
        {
            deactivate();
            return nRet;
        }

        impl_->publisher = std::make_shared<PublisherHandle>(
            makePublisher(cam_name_.empty() ? sn_code_ : cam_name_));

        // 处理器只捕获智能指针：回调晚于本对象退出时依然安全
        const auto device = impl_->device;
        const auto publisher = impl_->publisher;
        const auto clock = impl_->clock;
        const std::string frame_id = cam_name_;

        impl_->grabber = std::make_unique<Grabber>();
        nRet = impl_->grabber->attach(impl_->device,
                                     [device, publisher, clock, frame_id](MV_FRAME_OUT *frame)
                                     {
                                         PublishFrame(device, publisher, clock, frame_id, frame);
                                     },
                                     kImageBufferNodes);
        if (nRet != MV_OK)
        {
            deactivate();
            return nRet;
        }

        return MV_OK;
    }

    int HikCamare::start()
    {
        if (!impl_->grabber)
            return MV_E_GC_GENERIC; // 尚未 activate
        return impl_->grabber->startGrabbing();
    }

    int HikCamare::stop()
    {
        if (!impl_->grabber)
            return MV_OK;
        return impl_->grabber->stopGrabbing();
    }

    int HikCamare::deactivate()
    {
        if (!impl_->device && !impl_->publisher && !impl_->grabber)
            return MV_OK; // 幂等

        if (impl_->grabber)
            impl_->grabber->detach(); // 停流 + 释放回调上下文（此后不会再有新帧）

        // 等 Zenoh 归还所有在途图像缓存（队列拥塞时可能要等到会话销毁才释放）
        if (impl_->device)
        {
            const bool drained = impl_->device->waitFramesIdle(std::chrono::milliseconds(kFrameDrainTimeoutMs));
#ifndef NDEBUG
            if (!drained)
                printf("Camera %s: %zu frame(s) still held by Zenoh\n", sn_code_.c_str(),
                       impl_->device->framesInFlight());
#endif
            // 仍有在途帧时 close() 会拒绝关闭：设备在最后一个 payload 释放后才会关闭，
            // 从而不会出现 Zenoh 读取已释放图像缓存的情况
            impl_->device->close();
        }

        impl_->publisher.reset(); // 析构中撤销 Zenoh 资源
        impl_->grabber.reset();
        impl_->device.reset();

        return MV_OK;
    }

    int HikCamare::calibrateTimestamp()
    {
        if (!impl_->active())
            return MV_E_GC_GENERIC;

        uint64_t unix_ns = 0;
        uint64_t device_ticks = 0;
        const int nRet = impl_->device->latchTimestamp(unix_ns, device_ticks);
        if (nRet != MV_OK)
            return nRet;

        // 与取图回调使用同一套换算：dev_ts_ns = ticks * ns_per_tick，offset = unix - dev_ts_ns。
        // 注：unix_ns 在锁存命令返回后才读取，因此偏移天然偏晚一个命令往返（本实验测得 0.5~4 ms）。
        const uint64_t offset_ns = unix_ns - impl_->clock->toUnixNs(device_ticks);
        impl_->clock->setOffset(offset_ns);
#ifndef NDEBUG
        printf("%llu\n", offset_ns);
#endif
        return MV_OK;
    }

    bool HikCamare::isGrabbing() const
    {
        return impl_->grabber && impl_->grabber->isGrabbing();
    }

    size_t HikCamare::framesInFlight() const
    {
        return impl_->device ? impl_->device->framesInFlight() : 0;
    }

    void HikCamare::debug() const
    {
        if (!impl_->device || !impl_->device->isOpen())
        {
            printf("debug: device is not open\n");
            return;
        }
        if (impl_->device->dumpGenICamXml() != MV_OK)
            printf("MV_XML_GetGenICamXML fail!\n");
    }

} // namespace hikcamare
