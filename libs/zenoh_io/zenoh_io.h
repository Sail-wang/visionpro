#pragma once
#ifndef PV_ZENOH_IO_H
#define PV_ZENOH_IO_H

// ============================================================
// Zenoh 封装（pimpl）：上层编译单元不包含 zenoh 头。
//
//   * Session        RAII 会话；open() 失败返回 Status（不抛异常）
//   * Publisher      声明即带 QoS；put 原始字节；可选订阅者计数（matching 通告）
//   * Subscriber     回调里只做"取字节 + 入队"，绝不阻塞
//   * Queryable      查询回调（控制面），回调里只投递
//   * query()        请求/响应（超时可选）
//
// QoS 预设（与 50-messages.md §6 对应）：
//   kRealTimeDrop  preview H.264：DROP + RealTime
//   kDataDrop      tags / 状态：DROP + Data
//   kDataBlock     IMU / 里程计 / pose：BLOCK + Data
// ============================================================

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core/common/status.h"

namespace pv::zenoh_io
{
    enum class Qos
    {
        RealTimeDrop,
        DataDrop,
        DataBlock,
    };

    struct SessionConfig
    {
        std::string mode = "peer";             // "peer" | "client" | "router"
        std::string listen = "";               // router: "tcp/0.0.0.0:7447"
        std::vector<std::string> connect;      // client: 要连的端点
        std::string name;                      // 可选
        bool multicast_scouting = true;
    };

    class Session
    {
    public:
        Session();
        ~Session();
        Session(Session &&) noexcept;
        Session &operator=(Session &&) noexcept;
        Session(const Session &) = delete;
        Session &operator=(const Session &) = delete;

        Status open(const SessionConfig &cfg);
        bool isOpen() const { return impl_ != nullptr; }
        void close();
        std::string info() const; // zid / 模式，诊断用
        size_t peerCount() const; // 已连上的 peer / router 数（诊断）

        // 回环端点（测试 / 单机）：返回可 connect 的端点字符串
        static SessionConfig peerLoopback();

        struct Impl;
        Impl &impl() { return *impl_; }
        Impl *raw() const { return impl_.get(); }

    private:
        std::unique_ptr<Impl> impl_;
    };

    // 发布者：声明时固定 key 与 QoS；subscriberCount 由 matching 通告维护（若构建支持）。
    class Publisher
    {
    public:
        Publisher();
        ~Publisher();
        Publisher(Publisher &&) noexcept;
        Publisher &operator=(Publisher &&) noexcept;
        Publisher(const Publisher &) = delete;
        Publisher &operator=(const Publisher &) = delete;

        // 成功后 valid()
        Status declare(Session &session, const std::string &key, Qos qos);
        bool valid() const { return impl_ != nullptr; }
        void undeclare();
        const std::string &key() const { return key_; }

        // 原始字节；返回 false 表示 zenoh 拒绝（通常为未声明）
        bool put(const uint8_t *data, size_t size);
        bool put(const std::vector<uint8_t> &data) { return put(data.data(), data.size()); }
        bool putString(const std::string &s) { return put(reinterpret_cast<const uint8_t *>(s.data()), s.size()); }

        // 订阅者计数（懒加载依据）。构建不支持 matching 时返回 -1（调用方应回退控制消息）。
        int subscriberCount() const;
        bool hasSubscriberTracking() const;

        struct Impl;

    private:
        std::unique_ptr<Impl> impl_;
        std::string key_;
    };

    using BytesCallback = std::function<void(const std::string &key, const uint8_t *data, size_t size)>;
    using DropCallback = std::function<void()>;

    // 订阅者：key 可含通配（pv/cameras/+/tags）。回调在 zenoh 线程，必须非阻塞。
    class Subscriber
    {
    public:
        Subscriber();
        ~Subscriber();
        Subscriber(Subscriber &&) noexcept;
        Subscriber &operator=(Subscriber &&) noexcept;
        Subscriber(const Subscriber &) = delete;
        Subscriber &operator=(const Subscriber &) = delete;

        Status declare(Session &session, const std::string &key, BytesCallback on_bytes, DropCallback on_drop = {});
        void undeclare();
        bool valid() const { return impl_ != nullptr; }

        struct Impl;

    private:
        std::unique_ptr<Impl> impl_;
    };

    // 一次查询请求：给 queryable 回调
    struct QueryRequest
    {
        std::string key;
        std::string parameters;
        std::vector<uint8_t> payload; // 可为空
        void *native = nullptr;       // 供 Reply 使用，上层不碰
    };

    class Queryable;

    // 回复工具：在 queryable 回调里调用 reply（只能回复一次）
    class QueryReply
    {
    public:
        QueryReply(Queryable &q, const QueryRequest &req);
        void replyBytes(const std::string &key, const std::vector<uint8_t> &payload);
        void replyJson(const std::string &key, const std::string &json);
        void replyError(const std::string &message);

    private:
        Queryable &q_;
        const QueryRequest &req_;
    };

    using QueryCallback = std::function<void(const QueryRequest &req, QueryReply &reply)>;

    class Queryable
    {
    public:
        Queryable();
        ~Queryable();
        Queryable(Queryable &&) noexcept;
        Queryable &operator=(Queryable &&) noexcept;
        Queryable(const Queryable &) = delete;
        Queryable &operator=(const Queryable &) = delete;

        Status declare(Session &session, const std::string &key, QueryCallback on_query, DropCallback on_drop = {});
        void undeclare();
        bool valid() const { return impl_ != nullptr; }
        void reply(const QueryRequest &req, const std::string &key, const std::vector<uint8_t> &payload);

        struct Impl;

    private:
        std::unique_ptr<Impl> impl_;
        friend class QueryReply;
    };

    struct QueryReplyItem
    {
        std::string key;
        std::vector<uint8_t> payload;
    };

    // 发起查询（阻塞直到收齐或超时）。返回 false 表示超时/无应答。
    bool query(Session &session, const std::string &key, const std::string &parameters,
               std::vector<QueryReplyItem> &out, std::chrono::milliseconds timeout, std::string *err = nullptr,
               const std::vector<uint8_t> *payload = nullptr);

    // key 工具：pv/cameras/{sn}/tags
    std::string cameraKey(const std::string &sn, const std::string &leaf);
} // namespace pv::zenoh_io

#endif // PV_ZENOH_IO_H
