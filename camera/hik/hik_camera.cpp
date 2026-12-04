#include "hik_camera.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <malloc.h>
#include <thread>
#include <vector>

#include "libs/platform/platform.h"
#include "libs/protocol/protocol.h"

namespace pv::hik
{
    using pv::core::CameraClock;

    namespace
    {
        // 关设备前等待在途帧归还的最长时间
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
                // 实测比值优先：DeviceTimestampIncrement 是标称值（本机实测偏差 0.2%，
                // 直接用它会带来 ~2 ms/s 的偏移漂移）。Uptime 为秒级分辨率，开机 ≥1 h 时量化噪声 < 280 ppm。
                if (uptime.nCurValue >= 3600)
                {
                    ns_per_tick = from_freq;
                    return MV_OK;
                }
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

        pv::PixelEncoding PixelTypeToEncoding(MvGvspPixelType pixel_type)
        {
            switch (pixel_type)
            {
            case PixelType_Gvsp_Mono8:
                return pv::PixelEncoding::Mono8;
            case PixelType_Gvsp_RGB8_Packed:
                return pv::PixelEncoding::Rgb8;
            case PixelType_Gvsp_BGR8_Packed:
                return pv::PixelEncoding::Bgr8;
            case PixelType_Gvsp_BayerRG8:
                return pv::PixelEncoding::BayerRggb8;
            case PixelType_Gvsp_BayerBG8:
                return pv::PixelEncoding::BayerBggr8;
            case PixelType_Gvsp_BayerGR8:
                return pv::PixelEncoding::BayerGrbg8;
            case PixelType_Gvsp_BayerGB8:
                return pv::PixelEncoding::BayerGbrg8;
            default:
                return pv::PixelEncoding::Unknown;
            }
        }

        uint64_t HostNowNs()
        {
            return static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch())
                    .count());
        }

        // ============================================================
        // 像素缓存池：页对齐分配，析构自动释放；不依赖 MVS 的任何分配接口
        // ============================================================
        struct AlignedDeleter
        {
            void operator()(uint8_t *ptr) const noexcept { _aligned_free(ptr); }
        };
        using AlignedBlock = std::unique_ptr<uint8_t, AlignedDeleter>;

        class PixelPool
        {
        public:
            static std::shared_ptr<PixelPool> create(unsigned int count, size_t bytes)
            {
                if (count == 0 || bytes == 0)
                    return nullptr;

                auto pool = std::shared_ptr<PixelPool>(new PixelPool());
                pool->bytes_ = bytes;
                pool->blocks_.reserve(count);
                for (unsigned int i = 0; i < count; ++i)
                {
                    auto block = AlignedBlock(static_cast<uint8_t *>(_aligned_malloc(bytes, kPageAlign)));
                    if (!block)
                        return nullptr; // 已分配的部分随 shared_ptr 析构自动释放
                    std::memset(block.get(), 0, bytes);
                    pool->blocks_.push_back(std::move(block));
                }
                return pool;
            }

            uint8_t *at(unsigned int index) const { return blocks_[index].get(); }
            unsigned int count() const { return static_cast<unsigned int>(blocks_.size()); }
            size_t bytes() const { return bytes_; }

        private:
            static constexpr size_t kPageAlign = 4096;

            PixelPool() = default;

            std::vector<AlignedBlock> blocks_;
            size_t bytes_ = 0;
        };

        // ============================================================
        // 把缓存池注册给驱动（驱动直接往里写 = 零拷贝），析构自动注销
        // ============================================================
        class RegisteredBuffers
        {
        public:
            static std::unique_ptr<RegisteredBuffers> create(const std::shared_ptr<DeviceSession> &device,
                                                             std::shared_ptr<PixelPool> pool)
            {
                if (!device || !device->isOpen() || !pool)
                    return nullptr;

                auto registration =
                    std::unique_ptr<RegisteredBuffers>(new RegisteredBuffers(device, std::move(pool)));

                void *const handle = device->nativeHandle();
                for (unsigned int i = 0; i < registration->pool_->count(); ++i)
                {
                    // pUser 只要非空即可；驱动会原样回传
                    void *const tag = reinterpret_cast<void *>(static_cast<uintptr_t>(i) + 1);
                    if (MV_CC_RegisterBuffer(handle, registration->pool_->at(i), registration->pool_->bytes(), tag) !=
                        MV_OK)
                    {
#ifndef NDEBUG
                        printf("RegisterBuffer fail at #%u\n", i);
#endif
                        return nullptr; // 已注册的部分由析构函数注销
                    }
                    ++registration->registered_;
                }
                return registration;
            }

            ~RegisteredBuffers() { unregister(); }

            RegisteredBuffers(const RegisteredBuffers &) = delete;
            RegisteredBuffers &operator=(const RegisteredBuffers &) = delete;

            void unregister()
            {
                if (!device_ || registered_ == 0)
                    return;

                void *const handle = device_->nativeHandle();
                if (handle)
                {
                    for (unsigned int i = 0; i < registered_; ++i)
                        MV_CC_UnRegisterBuffer(handle, pool_->at(i));
                }
                registered_ = 0;
            }

        private:
            RegisteredBuffers(std::shared_ptr<DeviceSession> device, std::shared_ptr<PixelPool> pool)
                : device_(std::move(device)), pool_(std::move(pool))
            {
            }

            std::shared_ptr<DeviceSession> device_;
            std::shared_ptr<PixelPool> pool_;
            unsigned int registered_ = 0;
        };

        // ============================================================
        // 一帧的像素所有权：析构时把这块驱动缓存交还。
        // 同时持有设备会话与缓存池，保证"帧还在用"时它们不会被提前销毁。
        // ============================================================
        class MvsPixelLease final : public pv::PixelLease
        {
        public:
            MvsPixelLease(std::shared_ptr<DeviceSession> device, std::shared_ptr<PixelPool> pool, MV_FRAME_OUT frame)
                : device_(std::move(device)), pool_(std::move(pool)), frame_(frame)
            {
                data_ = frame_.pBufAddr;
                size_ = frame_.stFrameInfo.nFrameLen;
            }

            ~MvsPixelLease() override
            {
                // 归还给驱动：驱动随后才会复用这块缓存
                device_->releaseFrame(frame_);
            }

        private:
            std::shared_ptr<DeviceSession> device_;
            // 只用于延长缓存池寿命，不直接访问；缓存指针指向池内
            std::shared_ptr<PixelPool> pool_;
            MV_FRAME_OUT frame_{};
        };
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
        // weak 引用：所有持有者都释放后允许重新初始化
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

    std::string DeviceList::ModelOf(const MV_CC_DEVICE_INFO *info)
    {
        if (!info)
            return {};
        if (info->nTLayerType & (MV_USB_DEVICE | MV_VIR_USB_DEVICE))
            return FixedString(info->SpecialInfo.stUsb3VInfo.chModelName,
                               sizeof(info->SpecialInfo.stUsb3VInfo.chModelName));
        if (info->nTLayerType & (MV_GIGE_DEVICE | MV_VIR_GIGE_DEVICE))
            return FixedString(info->SpecialInfo.stGigEInfo.chModelName,
                               sizeof(info->SpecialInfo.stGigEInfo.chModelName));
        return {};
    }

    std::string DeviceList::AddressOf(const MV_CC_DEVICE_INFO *info)
    {
        if (!info)
            return {};
        char buf[64] = {};
        if (info->nTLayerType & (MV_USB_DEVICE | MV_VIR_USB_DEVICE))
        {
            const auto &u = info->SpecialInfo.stUsb3VInfo;
            std::snprintf(buf, sizeof(buf), "usb:%u/%u", u.nDeviceAddress, u.nDeviceNumber);
        }
        else if (info->nTLayerType & (MV_GIGE_DEVICE | MV_VIR_GIGE_DEVICE))
        {
            const auto &g = info->SpecialInfo.stGigEInfo;
            const unsigned int ip = g.nNetExport; // 主机序
            std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", (ip >> 24) & 0xFF, (ip >> 16) & 0xFF, (ip >> 8) & 0xFF,
                          ip & 0xFF);
        }
        return buf;
    }

    std::vector<DeviceInfo> DeviceList::toDeviceInfos(uint64_t now_ns) const
    {
        std::vector<DeviceInfo> out;
        out.reserve(list_.nDeviceNum);
        for (unsigned int i = 0; i < list_.nDeviceNum; ++i)
        {
            const MV_CC_DEVICE_INFO *info = at(i);
            if (!info)
                continue;
            DeviceInfo d;
            d.serial = SerialOf(info);
            if (d.serial.empty())
                continue;
            d.vendor = "hik";
            d.model = ModelOf(info);
            d.user_defined_name = NameOf(info);
            d.transport = (info->nTLayerType & (MV_GIGE_DEVICE | MV_VIR_GIGE_DEVICE)) ? "gige" : "usb3";
            d.address = AddressOf(info);
            d.first_seen_ns = d.last_seen_ns = now_ns;
            d.present = true;
            d.ever_seen = true;
            out.push_back(std::move(d));
        }
        return out;
    }

    const MV_CC_DEVICE_INFO *DeviceList::at(unsigned int index) const
    {
        if (index >= list_.nDeviceNum)
            return nullptr;
        return list_.pDeviceInfo[index];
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
                // 还有在途帧：此时关设备会释放这些内存，而交付方稍后仍可能访问（悬空）。
                // 由调用方保证本函数只在取流停止且帧归还后才被调用。
#ifndef NDEBUG
                printf("Close Device skipped: %zu frame(s) still held\n", in_flight_);
#endif
                return;
            }
        }

        exception_handler_ = nullptr; // 先断开回调，再关设备
        MV_CC_RegisterExceptionCallBack(handle_, nullptr, nullptr);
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

    int DeviceSession::setInt(const char *feature, uint64_t value) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        return MV_CC_SetIntValueEx(handle_, feature, static_cast<int64_t>(value));
    }

    int DeviceSession::setFloat(const char *feature, double value) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        return MV_CC_SetFloatValue(handle_, feature, static_cast<float>(value));
    }

    int DeviceSession::getFloat(const char *feature, double &out) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        MVCC_FLOATVALUE v{};
        const int nRet = MV_CC_GetFloatValue(handle_, feature, &v);
        if (nRet == MV_OK)
            out = static_cast<double>(v.fCurValue);
        return nRet;
    }

    int DeviceSession::getBool(const char *feature, bool &out) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        bool v = false;
        const int nRet = MV_CC_GetBoolValue(handle_, feature, &v);
        if (nRet == MV_OK)
            out = v;
        return nRet;
    }

    int DeviceSession::setBool(const char *feature, bool value) const
    {
        if (!handle_)
            return MV_E_GC_GENERIC;
        return MV_CC_SetBoolValue(handle_, feature, value);
    }

    namespace
    {
        void __stdcall ExceptionTrampoline(unsigned int nMsg, void *pUser)
        {
            auto *self = static_cast<DeviceSession *>(pUser);
            if (self)
                self->onSdkException(nMsg);
        }
    }

    void DeviceSession::setExceptionHandler(std::function<void(unsigned int)> handler)
    {
        if (!handle_)
            return;
        exception_handler_ = std::move(handler);
        // pUser 指向本对象；对象由 shared_ptr 持有且 lifetime 覆盖回调注册期（close 时先注销）
        MV_CC_RegisterExceptionCallBack(handle_, &ExceptionTrampoline, this);
    }

    void DeviceSession::clearExceptionHandler()
    {
        if (handle_ && exception_handler_)
        {
            MV_CC_RegisterExceptionCallBack(handle_, nullptr, nullptr);
        }
        exception_handler_ = nullptr;
    }

    void DeviceSession::onSdkException(unsigned int nMsg) const
    {
        if (exception_handler_)
            exception_handler_(nMsg); // 必须非阻塞：只投递事件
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

    uint64_t DeviceSession::payloadSize() const
    {
        if (!handle_)
            return 0;

        uint64_t size = 0;
        unsigned int alignment = 0;
        if (MV_CC_GetPayloadSize(handle_, &size, &alignment) != MV_OK)
            return 0;
        return size;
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
        if (in_flight_ > peak_in_flight_)
            peak_in_flight_ = in_flight_;
    }

    size_t DeviceSession::peakInFlight() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return peak_in_flight_;
    }

    void DeviceSession::releaseFrame(MV_FRAME_OUT frame)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (in_flight_ > 0)
            --in_flight_;

        // handle_ 为空说明设备已关闭，此时驱动缓存随设备一起失效，无需（也不能）归还
        if (handle_)
        {
            const int nRet = MV_CC_FreeImageBuffer(handle_, &frame);
            if (nRet != MV_OK)
            {
#ifndef NDEBUG
                printf("FreeImageBuffer fail! [0x%x]\n", nRet);
#endif
            }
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
        FrameHandler handler;
        std::function<void(MV_FRAME_OUT *)> releaseFrame; // 停止取流期间到达的帧：不再发布，但要归还
        std::atomic<bool> publishing{false};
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
                ctx->releaseFrame(frame); // 停止取流期间：直接归还，避免驱动缓存被占住
        }
        catch (const std::exception &e)
        {
            (void)e;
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

        // buffer_nodes == 0 表示调用方已把自有缓冲区注册给驱动，SDK 不需要自己的缓存节点
        if (buffer_nodes > 0)
        {
            const int nRet = MV_CC_SetImageNodeNum(handle, buffer_nodes);
            if (nRet != MV_OK)
            {
#ifndef NDEBUG
                printf("SetImageNodeNum fail! [0x%x]\n", nRet);
#endif
                return nRet;
            }
        }

        auto ctx = std::make_shared<CallbackContext>();
        ctx->handler = std::move(handler);
        // 上下文强引用设备：只要回调可能被调用，设备会话就一定存活
        ctx->releaseFrame = [device](MV_FRAME_OUT *frame) { device->releaseFrame(*frame); };
        ctx->self = ctx; // 自持，直到 detach() 确认回调已退出

        // bAutoFree=false：回调返回后 SDK 不回收图像缓存，由处理器归还（零拷贝的前提）
        const int nRet = MV_CC_RegisterImageCallBackEx2(handle, &Grabber::Trampoline, ctx.get(), false);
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

        // 先关闭发布闸门：之后到达的帧直接归还。等在途帧都归还后再停流，原因是
        // MVS 要求 FreeImageBuffer 在取流期间调用（停流后调用会返回 MV_E_CALLORDER）。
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

    // ============================================================
    // 第 4 层：实现 ICamera 的门面（pImpl）
    // ============================================================

    // 一帧的交付：构造 FrameMeta（时钟用 CameraClock），包装 PixelLease，交给 sink。
    struct DeliverContext
    {
        std::shared_ptr<DeviceSession> device;
        std::shared_ptr<PixelPool> pool; // 只用于延长缓存池寿命
        std::shared_ptr<CameraClock> clock;
        std::shared_ptr<std::atomic<uint64_t>> sequence;
        std::shared_ptr<std::atomic<uint64_t>> delivered;
        std::shared_ptr<std::atomic<uint64_t>> dropped;
        std::string frame_id; // 序列号（主键）
    };

    static void DeliverFrame(const std::shared_ptr<DeliverContext> &ctx, FrameSink *sink, MV_FRAME_OUT *frame)
    {
        const MV_FRAME_OUT_INFO_EX &fi = frame->stFrameInfo;
        if (frame->pBufAddr == nullptr || fi.nFrameLen == 0 || fi.nExtendHeight == 0)
        {
            ctx->device->releaseFrame(*frame); // 空帧也占着驱动缓存，必须归还
            ctx->dropped->fetch_add(1, std::memory_order_relaxed);
            return;
        }

        const uint64_t host_arrival = pv::platform::unixNowNs();
        const uint64_t device_ticks = (static_cast<uint64_t>(fi.nDevTimeStampHigh) << 32) | fi.nDevTimeStampLow;
        const double dev_ns = ctx->clock->deviceTicksToNs(device_ticks);

        // 水印（曝光结束）做锚点：SDK 已解析 nSecondCount/nCycleCount/nCycleOffset。
        // nSecondCount == 0 && nCycleCount == 0 && nCycleOffset == 0 视为水印未开启。
        const bool has_wm = !(fi.nSecondCount == 0 && fi.nCycleCount == 0 && fi.nCycleOffset == 0);
        ctx->clock->onWatermarkFrame(dev_ns, fi.nSecondCount, fi.nCycleCount, fi.nCycleOffset, host_arrival, has_wm);

        pv::FrameMeta meta;
        meta.seq = ctx->sequence->fetch_add(1, std::memory_order_relaxed) + 1;
        meta.device_ts_ns = static_cast<uint64_t>(ctx->clock->toUnixNs(dev_ns));
        meta.host_ts_ns = host_arrival;
        meta.width = fi.nExtendWidth;
        meta.height = fi.nExtendHeight;
        meta.step = fi.nFrameLen / fi.nExtendHeight;
        meta.size = fi.nFrameLen;
        meta.encoding = PixelTypeToEncoding(fi.enPixelType);
        meta.frame_num = fi.nFrameNum;
        std::snprintf(meta.frame_id, sizeof(meta.frame_id), "%s", ctx->frame_id.c_str());

        ctx->device->holdFrame();
        // 交出去之前先记账；MvsPixelLease 析构时归还。
        auto lease = std::make_unique<MvsPixelLease>(ctx->device, ctx->pool, *frame);
        sink->publish(pv::makeFrame(meta, std::move(lease)));
        ctx->delivered->fetch_add(1, std::memory_order_relaxed);
    }

    struct HikCamera::Impl
    {
        std::shared_ptr<MvsRuntime> runtime; // 必须最先声明：持有 SDK 初始化
        std::shared_ptr<DeviceSession> device;
        FrameSink *sink = nullptr;          // 不拥有：由 CameraManager 保证生命周期覆盖取流期
        std::shared_ptr<PixelPool> pool;
        std::unique_ptr<RegisteredBuffers> registration; // 需先于 pool 销毁
        std::shared_ptr<CameraClock> clock = std::make_shared<CameraClock>();
        std::shared_ptr<std::atomic<uint64_t>> sequence = std::make_shared<std::atomic<uint64_t>>(0);
        std::shared_ptr<std::atomic<uint64_t>> delivered = std::make_shared<std::atomic<uint64_t>>(0);
        std::shared_ptr<std::atomic<uint64_t>> dropped = std::make_shared<std::atomic<uint64_t>>(0);
        std::shared_ptr<DeliverContext> deliver;
        std::unique_ptr<Grabber> grabber; // 最后声明：最先销毁

        CameraSettings applied;
        DisconnectHandler on_disconnect;
        std::atomic<bool> disconnected{false};
        std::function<void()> notify_control; // 唤醒控制线程（可选）
        double fps_ema = 0.0;
        uint64_t fps_last_ns = 0;
        uint64_t fps_last_frames = 0;

        bool active() const { return device && device->isOpen(); }
    };

    HikCamera::HikCamera(std::string serial, Options options)
        : impl_(std::make_unique<Impl>()), serial_(std::move(serial)), options_(options)
    {
        descriptor_.serial = serial_;
        descriptor_.vendor = "hik";
        descriptor_.alias = serial_;
    }

    HikCamera::~HikCamera() { close(); }

    HikCamera::HikCamera(HikCamera &&other) noexcept
        : impl_(std::move(other.impl_)), serial_(std::move(other.serial_)), descriptor_(std::move(other.descriptor_)),
          options_(other.options_)
    {
        other.impl_ = std::make_unique<Impl>();
        other.descriptor_.serial = other.serial_;
    }

    HikCamera &HikCamera::operator=(HikCamera &&other) noexcept
    {
        if (this != &other)
        {
            close();
            impl_ = std::move(other.impl_);
            serial_ = std::move(other.serial_);
            descriptor_ = std::move(other.descriptor_);
            options_ = other.options_;
            other.impl_ = std::make_unique<Impl>();
        }
        return *this;
    }

    const CameraDescriptor &HikCamera::descriptor() const { return descriptor_; }

    CameraCapabilities HikCamera::capabilities() const
    {
        CameraCapabilities c;
        c.pixel_formats = {"Mono8", "BayerRG8", "RGB8", "BGR8"};
        c.resolutions = {{1440, 1080}, {720, 540}, {640, 480}};
        c.fps_max = 120.0;
        c.exposure_live = true;
        c.gain_live = true;
        c.exposure_min_us = 15.0;
        c.exposure_max_us = 1000000.0;
        c.gain_min_db = 0.0;
        c.gain_max_db = 20.0;
        if (impl_->active())
        {
            double v = 0;
            if (impl_->device->getFloat("ExposureTime", v) == MV_OK)
                c.exposure_max_us = std::max(c.exposure_max_us, v);
        }
        return c;
    }

    Status HikCamera::open(const DeviceInfo &info, const CameraSettings &settings)
    {
        if (impl_->active())
        {
            if (impl_->applied == settings || settings.empty())
                return Status::Ok(); // 幂等
            close();
        }
        if (info.serial != serial_)
            return Status::error(1, "device serial mismatch: " + info.serial + " != " + serial_);

        impl_->runtime = MvsRuntime::acquire();
        if (!impl_->runtime)
            return Status::error(1, "MV_CC_Initialize failed");

        impl_->device = std::make_shared<DeviceSession>();
        // open() 需要 MV_CC_DEVICE_INFO：由调用方（控制线程）在枚举后立刻深拷贝的 SDK 指针传入。
        // 这里通过 info.address/transport 无法还原 SDK 结构，所以 CameraManager 把 SDK 原始指针放在
        // DeviceInfo 之外的"会话参数"里；见 openNative()。
        return Status::error(2, "use openNative(MV_CC_DEVICE_INFO*)");
    }

    // 控制线程调用：拿着枚举得到的 SDK 指针打开（指针只在本次调用内有效，之后深拷贝进注册表）
    Status HikCamera::openNative(const MV_CC_DEVICE_INFO *info, const CameraSettings &settings)
    {
        if (!info)
            return Status::error(1, "null device info");
        close();

        impl_->runtime = MvsRuntime::acquire();
        if (!impl_->runtime)
            return Status::error(1, "MV_CC_Initialize failed");

        impl_->device = std::make_shared<DeviceSession>();
        int nRet = impl_->device->open(info);
        if (nRet != MV_OK)
        {
            impl_->device.reset();
            return Status::error(nRet, "MV_CC_OpenDevice failed");
        }
        descriptor_.model = DeviceList::ModelOf(info);
        descriptor_.alias = impl_->device->userDefinedName().empty() ? serial_ : impl_->device->userDefinedName();

        // 断线回调：SDK 线程只置标志 + 通知控制线程，不阻塞
        impl_->disconnected.store(false);
        std::weak_ptr<DeviceSession> weak = impl_->device;
        std::string sn = serial_;
        impl_->device->setExceptionHandler([this, sn](unsigned int msg) {
            if (msg == MV_EXCEPTION_DEV_DISCONNECT)
            {
                impl_->disconnected.store(true, std::memory_order_relaxed);
                if (impl_->on_disconnect)
                    impl_->on_disconnect(sn);
                if (impl_->notify_control)
                    impl_->notify_control();
            }
        });

        // 连续采集 + 应用设置
        if ((nRet = impl_->device->setEnumUInt("TriggerMode", 0)) != MV_OK)
        {
            close();
            return Status::error(nRet, "TriggerMode off failed");
        }

        Status st = applyAll(settings);
        if (!st.ok())
        {
            close();
            return st;
        }

        // 时基：DeviceTimestampIncrement 语义不可信，用 uptime 比值
        uint64_t reported = 0;
        if (impl_->device->getIntValue("DeviceTimestampIncrement", reported) != MV_OK)
            reported = 0;
        double ns_per_tick = 0.0;
        if (ResolveNsPerTick(impl_->device->nativeHandle(), reported, ns_per_tick) != MV_OK || ns_per_tick <= 0.0)
        {
            close();
            return Status::error(1, "resolve ns_per_tick failed");
        }
        impl_->clock->setNsPerTick(ns_per_tick);

        // 水印（曝光结束时戳）：能开就开，开不了走锁存降级
        bool wm_on = false;
        if (impl_->device->setEnumUInt("FrameSpecInfoSelector", 0 /*Timestamp*/) == MV_OK)
            wm_on = impl_->device->setBool("FrameSpecInfo", true) == MV_OK;
        if (!wm_on)
        {
            // 降级：锁存一次拿初始偏移
            uint64_t unix_ns = 0, ticks = 0;
            if (impl_->device->latchTimestamp(unix_ns, ticks) == MV_OK)
                impl_->clock->onLatchSample(unix_ns, impl_->clock->deviceTicksToNs(ticks));
        }

        // 缓冲池：节点数 = 槽数 + 消费者数 + 余量，由 Options.buffers 给定
        const uint64_t payload = impl_->device->payloadSize();
        impl_->pool = PixelPool::create(options_.buffers, static_cast<size_t>(payload));
        if (!impl_->pool)
        {
            close();
            return Status::error(1, "pixel pool alloc failed");
        }
        impl_->registration = RegisteredBuffers::create(impl_->device, impl_->pool);
        if (!impl_->registration)
        {
            close();
            return Status::error(1, "register buffers failed");
        }

        impl_->applied = settings;
        return Status::Ok();
    }

    Status HikCamera::applyAll(const CameraSettings &s)
    {
        if (!impl_->active())
            return Status::error(1, "not open");
        int nRet = MV_OK;
        if (s.pixel_format)
        {
            unsigned int pf = PixelFormatFromString(*s.pixel_format);
            if (pf == 0)
                return Status::error(1, "unknown pixel format: " + *s.pixel_format);
            if ((nRet = impl_->device->setEnumUInt("PixelFormat", pf)) != MV_OK)
                return Status::error(nRet, "PixelFormat failed");
        }
        if (s.width && s.height)
        {
            if ((nRet = impl_->device->setInt("Width", *s.width)) != MV_OK ||
                (nRet = impl_->device->setInt("Height", *s.height)) != MV_OK)
                return Status::error(nRet, "Width/Height failed");
        }
        if (s.fps)
        {
            // AcquisitionFrameRateEnable 必须先开
            impl_->device->setBool("AcquisitionFrameRateEnable", true);
            if ((nRet = impl_->device->setFloat("AcquisitionFrameRate", *s.fps)) != MV_OK)
                return Status::error(nRet, "AcquisitionFrameRate failed");
        }
        if (s.exposure_us)
        {
            // 自动曝光关闭才能设曝光
            impl_->device->setEnumUInt("ExposureAuto", 0 /*Off*/);
            if ((nRet = impl_->device->setFloat("ExposureTime", *s.exposure_us)) != MV_OK)
                return Status::error(nRet, "ExposureTime failed");
        }
        if (s.gain_db)
        {
            impl_->device->setEnumUInt("GainAuto", 0);
            if ((nRet = impl_->device->setFloat("Gain", *s.gain_db)) != MV_OK)
                return Status::error(nRet, "Gain failed");
        }
        return Status::Ok();
    }

    Status HikCamera::applyLive(const CameraSettings &s)
    {
        if (!impl_->active())
            return Status::error(1, "not open");
        // 分辨率 / 像素格式不是 live 的：需要 close → open
        if (s.pixel_format || s.width || s.height)
            return Status::error(2, "non-live setting requires reopen");
        Status st = applyAll(s);
        if (st.ok())
            impl_->applied = s;
        return st;
    }

    Status HikCamera::start(FrameSink &sink)
    {
        if (!impl_->active())
            return Status::error(1, "not open");
        if (impl_->grabber && impl_->grabber->isGrabbing())
            return Status::Ok();
        impl_->sink = &sink;

        if (!impl_->deliver)
        {
            impl_->deliver = std::make_shared<DeliverContext>();
            impl_->deliver->device = impl_->device;
            impl_->deliver->pool = impl_->pool;
            impl_->deliver->clock = impl_->clock;
            impl_->deliver->sequence = impl_->sequence;
            impl_->deliver->delivered = impl_->delivered;
            impl_->deliver->dropped = impl_->dropped;
            impl_->deliver->frame_id = serial_;
        }
        const auto ctx = impl_->deliver;
        FrameSink *const sink_ptr = impl_->sink;

        impl_->grabber = std::make_unique<Grabber>();
        const int nRet = impl_->grabber->attach(
            impl_->device, [ctx, sink_ptr](MV_FRAME_OUT *frame) { DeliverFrame(ctx, sink_ptr, frame); },
            0u); // 缓冲区已注册，不需要 SDK 缓存节点
        if (nRet != MV_OK)
        {
            impl_->grabber.reset();
            return Status::error(nRet, "attach callback failed");
        }
        const int nStart = impl_->grabber->startGrabbing();
        if (nStart != MV_OK)
            return Status::error(nStart, "StartGrabbing failed");
        impl_->fps_last_ns = pv::platform::unixNowNs();
        impl_->fps_last_frames = 0;
        return Status::Ok();
    }

    Status HikCamera::stop()
    {
        if (!impl_->grabber)
            return Status::Ok();
        const int nRet = impl_->grabber->stopGrabbing();
        // 停流后等在途帧归还（管线手里的帧由 CameraManager 先停）
        if (impl_->device)
            impl_->device->waitFramesIdle(std::chrono::milliseconds(kFrameDrainTimeoutMs));
        return nRet == MV_OK ? Status::Ok() : Status::error(nRet, "StopGrabbing failed");
    }

    void HikCamera::close()
    {
        if (!impl_->device && !impl_->grabber)
            return;
        if (impl_->grabber)
            impl_->grabber->detach(); // 停流 + 等回调退出
        impl_->registration.reset();  // 注销缓冲区（必须早于 CloseDevice）
        if (impl_->device)
        {
            impl_->device->waitFramesIdle(std::chrono::milliseconds(kFrameDrainTimeoutMs));
            impl_->device->close();
        }
        impl_->grabber.reset();
        impl_->pool.reset();
        impl_->deliver.reset();
        impl_->device.reset();
        impl_->runtime.reset();
        impl_->sink = nullptr;
    }

    void HikCamera::setDisconnectHandler(DisconnectHandler handler)
    {
        impl_->on_disconnect = std::move(handler);
    }

    ClockInfo HikCamera::clockInfo() const { return impl_->clock->info(); }

    CameraStats HikCamera::stats() const
    {
        CameraStats s;
        s.frames = impl_->delivered->load(std::memory_order_relaxed);
        s.dropped = impl_->dropped->load(std::memory_order_relaxed);
        if (impl_->device)
        {
            s.in_flight = impl_->device->framesInFlight();
            s.peak_in_flight = impl_->device->peakInFlight();
        }
        const uint64_t now = pv::platform::unixNowNs();
        if (impl_->fps_last_ns)
        {
            const double dt = static_cast<double>(now - impl_->fps_last_ns) * 1e-9;
            if (dt > 0.5)
            {
                const uint64_t frames = s.frames;
                const double fps = static_cast<double>(frames - impl_->fps_last_frames) / dt;
                impl_->fps_ema = impl_->fps_ema == 0.0 ? fps : impl_->fps_ema * 0.8 + fps * 0.2;
                impl_->fps_last_ns = now;
                impl_->fps_last_frames = frames;
            }
        }
        s.fps = impl_->fps_ema;
        if (impl_->active())
        {
            uint64_t w = 0, h = 0;
            if (impl_->device->getIntValue("Width", w) == MV_OK && impl_->device->getIntValue("Height", h) == MV_OK)
            {
                s.width = static_cast<uint32_t>(w);
                s.height = static_cast<uint32_t>(h);
            }
        }
        return s;
    }

    bool HikCamera::isOpen() const { return impl_->active(); }
    bool HikCamera::isStreaming() const { return impl_->grabber && impl_->grabber->isGrabbing(); }
    void *HikCamera::nativeHandleForProbe() const { return impl_->device ? impl_->device->nativeHandle() : nullptr; }

    unsigned int PixelFormatFromString(const std::string &name)
    {
        if (name == "Mono8") return PixelType_Gvsp_Mono8;
        if (name == "BayerRG8") return PixelType_Gvsp_BayerRG8;
        if (name == "RGB8") return PixelType_Gvsp_RGB8_Packed;
        if (name == "BGR8") return PixelType_Gvsp_BGR8_Packed;
        return 0;
    }

    void HikCamera::onClockTick(uint64_t now_ns)
    {
        impl_->clock->tick(now_ns);
        latchClock();
    }

    void HikCamera::latchClock()
    {
        if (!impl_->active())
            return;
        // 水印路径有效（anchor==0 且窗口已有样本）时不混入锁存样本；
        // 水印被拒（anchor==2）时用锁存兜底，并把 anchor 标为 1。
        if (impl_->clock->info().anchor == 0 && impl_->clock->info().window_frames > 0)
            return;
        uint64_t unix_ns = 0, ticks = 0;
        const int nRet = impl_->device->latchTimestamp(unix_ns, ticks);
#ifndef NDEBUG
        printf("[hik] latch ret=0x%x ticks=%llu\n", nRet, (unsigned long long)ticks);
#endif
        if (nRet == MV_OK)
            impl_->clock->onLatchSample(unix_ns, impl_->clock->deviceTicksToNs(ticks));
    }

    void HikCamera::tickClock() { impl_->clock->tick(pv::platform::unixNowNs()); }
} // namespace pv::hik
