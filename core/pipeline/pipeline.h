#pragma once
#ifndef PV_PIPELINE_H
#define PV_PIPELINE_H

// ============================================================
// 管线框架（20-pipelines.md §1）。
//
//   * IPipeline：configure（只在未运行时）/ onFrame（只读借用）/ flush / stats
//   * PipelineContext：管线拿到的全部外部能力，由 CoreApp 注入（不直接依赖 zenoh / SDK）
//   * PipelineRunner：一个实例 = 一个线程 + 一个 hub Cursor；onFrame 抛异常 → 计数、继续；
//     连续 100 次 → Faulted
//   * PipelineRegistry：编译期注册表，map<string, PipelineFactory>
// ============================================================

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/common/status.h"
#include "libs/protocol/frame_hub.h"

namespace pv::core
{
    enum class PublishQos
    {
        RealTimeDrop,
        DataDrop,
        DataBlock,
    };

    struct PipelineSettings
    {
        std::string type;  // "preview" | "apriltag" | "calibration"
        std::string name;  // 同相机内唯一
        nlohmann::json config = nlohmann::json::object();
    };

    struct PipelineStats
    {
        uint64_t frames = 0;
        uint64_t skipped = 0;
        uint64_t errors = 0;
        double fps = 0;
        double latency_ms = 0;
        uint64_t bytes_out = 0;
        std::string backend; // 编码器 / 检测器后端名（可选）
    };

    enum class PipelineState
    {
        Unloaded,
        Configured,
        Running,
        Faulted,
    };

    const char *toString(PipelineState s);

    struct PipelineContext
    {
        std::string serial;
        std::string alias;
        // 发布：原始字节（热路径）。key 由管线在 configure 时拼好缓存。
        std::function<bool(const std::string &key, const uint8_t *data, size_t size, PublishQos)> publish;
        // 发布：JSON 镜像（低频）
        std::function<bool(const std::string &key, const nlohmann::json &)> publishJson;
        // 订阅者计数（懒加载依据）；返回 -1 表示不可用
        std::function<int(const std::string &key)> subscriberCount;
        // 日志（已格式化）
        std::function<void(const std::string &level, const std::string &msg)> log;
        std::atomic<bool> *shutdown = nullptr;
        // 内参（标定后更新；管线按需读取，可为空）
        std::shared_ptr<const nlohmann::json> intrinsics;
    };

    class IPipeline
    {
    public:
        virtual ~IPipeline() = default;
        virtual Status configure(const PipelineSettings &s, PipelineContext &ctx) = 0;
        virtual void onFrame(const Frame &frame) = 0;
        virtual void flush() {}
        virtual PipelineStats stats() const = 0;
    };

    using PipelineFactory = std::function<std::unique_ptr<IPipeline>()>;

    class PipelineRegistry
    {
    public:
        static PipelineRegistry &instance();
        void add(std::string type, PipelineFactory f);
        std::unique_ptr<IPipeline> create(const std::string &type) const;
        std::vector<std::string> types() const;

    private:
        mutable std::mutex mtx_;
        std::vector<std::pair<std::string, PipelineFactory>> factories_;
    };

#define PV_REGISTER_PIPELINE(TypeName, Class)                                                        \
    static const bool g_pv_pipeline_reg_##Class = [] {                                                \
        ::pv::core::PipelineRegistry::instance().add(                                                 \
            TypeName, [] { return std::unique_ptr<::pv::core::IPipeline>(new Class()); });           \
        return true;                                                                                 \
    }();

    // 管线运行时：线程 + Cursor。CameraManager 按 desired 创建/销毁。
    class PipelineRunner
    {
    public:
        PipelineRunner();
        ~PipelineRunner();
        PipelineRunner(PipelineRunner &&) noexcept;
        PipelineRunner &operator=(PipelineRunner &&) noexcept;
        PipelineRunner(const PipelineRunner &) = delete;
        PipelineRunner &operator=(const PipelineRunner &) = delete;

        // hub 由相机运行时持有，必须覆盖 runner 生命周期
        Status start(FrameHub &hub, std::shared_ptr<IPipeline> pipeline, const std::string &thread_name,
                     std::atomic<bool> *shutdown);
        void stop(); // 置位 → notify → join → flush
        PipelineState state() const { return state_.load(); }
        PipelineStats stats() const;
        const std::string &name() const { return name_; }
        bool wantUnload() const { return want_unload_.load(); } // 管线请求卸载（Preview 懒加载）

    private:
        void run();
        FrameHub *hub_ = nullptr;
        std::shared_ptr<IPipeline> pipeline_;
        std::thread thread_;
        std::string name_ = "pipeline";
        std::atomic<bool> *shutdown_ = nullptr;
        std::atomic<PipelineState> state_{PipelineState::Unloaded};
        std::atomic<bool> want_unload_{false};
        std::atomic<uint64_t> consecutive_errors_{0};
    };
} // namespace pv::core

#endif // PV_PIPELINE_H
