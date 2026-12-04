#include "hikcamare.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <malloc.h>
#include <thread>
#include <vector>

#include "frame_sink.h"
#include "protocol.h"

namespace hikcamare
{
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
                // 还有在途帧：此时关设备会释放这些内存，而交付方稍后仍可能访问（悬空）。
                // 由调用方保证本函数只在取流停止且帧归还后才被调用。
#ifndef NDEBUG
                printf("Close Device skipped: %zu frame(s) still held\n", in_flight_);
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
    // 第 4 层：相机门面（pImpl）
    // ============================================================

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

    // 把一节驱动缓存包装成 pv::Frame（元数据 + 像素所有权），交给 sink。
    static void DeliverFrame(const std::shared_ptr<DeviceSession> &device,
                             const std::shared_ptr<PixelPool> &pool,
                             pv::FrameSink *sink,
                             const std::shared_ptr<TimestampState> &clock,
                             const std::shared_ptr<std::atomic<uint64_t>> &sequence,
                             const std::string &frame_id,
                             MV_FRAME_OUT *frame)
    {
        const MV_FRAME_OUT_INFO_EX &fi = frame->stFrameInfo;

        // 空帧也占着驱动缓存，必须归还
        if (frame->pBufAddr == nullptr || fi.nFrameLen == 0)
        {
            device->releaseFrame(*frame);
            return;
        }

        pv::FrameMeta meta;
        meta.seq = sequence->fetch_add(1, std::memory_order_relaxed) + 1; // 本相机的单调帧序号
        const uint64_t device_ticks = ((uint64_t)fi.nDevTimeStampHigh << 32) | fi.nDevTimeStampLow;
        meta.device_ts_ns = clock->toUnixNs(device_ticks);
        meta.host_ts_ns = HostNowNs();
        meta.width = fi.nExtendWidth;
        meta.height = fi.nExtendHeight;
        meta.step = (fi.nExtendHeight > 0) ? fi.nFrameLen / fi.nExtendHeight : 0;
        meta.size = fi.nFrameLen;
        meta.encoding = PixelTypeToEncoding(fi.enPixelType);
        meta.frame_num = fi.nFrameNum;
        std::snprintf(meta.frame_id, sizeof(meta.frame_id), "%s", frame_id.c_str());

        // 交出去之前先记账；PixelLease 析构时归还
        device->holdFrame();
        auto lease = std::make_unique<MvsPixelLease>(device, pool, *frame);
        sink->publish(std::make_unique<const pv::Frame>(meta, std::move(lease)));
    }

    // 门面实现细节：设备会话、sink、缓存池、注册、取流会话、时标映射
    struct HikCamare::Impl
    {
        std::shared_ptr<DeviceSession> device;
        std::shared_ptr<pv::FrameSink> sink;
        std::shared_ptr<PixelPool> pool;
        std::unique_ptr<RegisteredBuffers> registration; // 需先于 pool 销毁
        std::shared_ptr<TimestampState> clock = std::make_shared<TimestampState>();
        std::shared_ptr<std::atomic<uint64_t>> sequence = std::make_shared<std::atomic<uint64_t>>(0);
        std::unique_ptr<Grabber> grabber; // 最后声明：最先销毁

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

    int HikCamare::activate(const DeviceList &devices, std::shared_ptr<pv::FrameSink> sink, Options options)
    {
        if (impl_->active())
            return MV_OK; // 幂等
        if (!sink)
            return MV_E_GC_GENERIC;

        const MV_CC_DEVICE_INFO *info = devices.findBySerial(sn_code_);
        if (!info)
        {
#ifndef NDEBUG
            printf("Device %s not find\n", sn_code_.c_str());
#endif
            return MV_E_GC_GENERIC;
        }

        impl_->sink = std::move(sink);

        impl_->device = std::make_shared<DeviceSession>();
        int nRet = impl_->device->open(info);
        if (nRet != MV_OK)
        {
            deactivate();
            return nRet;
        }
        cam_name_ = impl_->device->userDefinedName();

        // 连续采集模式（关闭触发），否则 StartGrabbing 会失败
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

        if (calibrateTimestamp() != MV_OK)
        {
            deactivate();
            return MV_E_CALLORDER;
        }

        // 缓冲区池：驱动直接往这里写，帧交付时把所有权转给 MVS 之外的使用方
        const uint64_t payload = impl_->device->payloadSize();
        impl_->pool = PixelPool::create(options.buffers, static_cast<size_t>(payload));
        if (!impl_->pool)
        {
#ifndef NDEBUG
            printf("Create pixel pool fail (%u x %llu)\n", options.buffers,
                   static_cast<unsigned long long>(payload));
#endif
            deactivate();
            return MV_E_RESOURCE;
        }

        impl_->registration = RegisteredBuffers::create(impl_->device, impl_->pool);
        if (!impl_->registration)
        {
#ifndef NDEBUG
            printf("Register buffers fail\n");
#endif
            deactivate();
            return MV_E_RESOURCE;
        }
#ifndef NDEBUG
        printf("  zero-copy: %u buffers x %llu bytes (%.1f MB)\n", options.buffers,
               static_cast<unsigned long long>(payload),
               static_cast<double>(options.buffers) * static_cast<double>(payload) / (1024.0 * 1024.0));
#endif

        // 处理器只捕获所需资源，回调晚于本对象退出时依然安全
        const auto device = impl_->device;
        const auto pool = impl_->pool;
        const auto clock = impl_->clock;
        const auto sequence = impl_->sequence;
        const std::string frame_id = cam_name_.empty() ? sn_code_ : cam_name_;
        pv::FrameSink *const sink_ptr = impl_->sink.get();

        impl_->grabber = std::make_unique<Grabber>();
        nRet = impl_->grabber->attach(
            impl_->device,
            [device, pool, sink_ptr, clock, sequence, frame_id](MV_FRAME_OUT *frame)
            {
                DeliverFrame(device, pool, sink_ptr, clock, sequence, frame_id, frame);
            },
            0u); // 缓冲区已注册，不需要 SDK 缓存节点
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
        if (!impl_->device && !impl_->grabber)
            return MV_OK; // 幂等

        // 1. 停流：关闸门 → 等在途帧归还 → StopGrabbing
        if (impl_->grabber)
            impl_->grabber->detach();

        // 2. 注销注册给驱动的缓冲区（必须早于 CloseDevice）
        impl_->registration.reset();

        if (impl_->device)
        {
            const bool drained = impl_->device->waitFramesIdle(std::chrono::milliseconds(kFrameDrainTimeoutMs));
#ifndef NDEBUG
            if (!drained)
                printf("Camera %s: %zu frame(s) still held\n", sn_code_.c_str(), impl_->device->framesInFlight());
#endif
            // 仍有在途帧时 close() 会拒绝关闭，避免读到已释放的图像缓存
            impl_->device->close();
        }

        impl_->grabber.reset();
        impl_->pool.reset();
        impl_->device.reset();
        impl_->sink.reset();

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
