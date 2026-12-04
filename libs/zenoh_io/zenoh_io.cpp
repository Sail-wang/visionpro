#include "zenoh_io.h"

#include <atomic>
#include <cstdio>
#include <mutex>
#include <stdexcept>

// zenoh 头只在本文件出现（pimpl）；Windows SDK 的 `interface` 宏冲突由包含顺序在各自进程入口处理
#include <zenoh.hxx>

namespace pv::zenoh_io
{
    namespace
    {
        zenoh::CongestionControl congestionOf(Qos q)
        {
            switch (q)
            {
            case Qos::RealTimeDrop:
            case Qos::DataDrop:
                return Z_CONGESTION_CONTROL_DROP;
            case Qos::DataBlock:
                return Z_CONGESTION_CONTROL_BLOCK;
            }
            return Z_CONGESTION_CONTROL_DROP;
        }
        zenoh::Priority priorityOf(Qos q)
        {
            switch (q)
            {
            case Qos::RealTimeDrop:
                return Z_PRIORITY_REAL_TIME;
            case Qos::DataDrop:
            case Qos::DataBlock:
                return Z_PRIORITY_DATA;
            }
            return Z_PRIORITY_DATA;
        }
    } // namespace

    // ============================================================
    // Session
    // ============================================================
    struct Session::Impl
    {
        std::unique_ptr<zenoh::Session> session;
    };

    Session::Session() = default;
    Session::~Session() { close(); }
    Session::Session(Session &&o) noexcept : impl_(std::move(o.impl_)) {}
    Session &Session::operator=(Session &&o) noexcept
    {
        if (this != &o)
        {
            close();
            impl_ = std::move(o.impl_);
        }
        return *this;
    }

    Status Session::open(const SessionConfig &cfg)
    {
        close();
        try
        {
            zenoh::ZResult cerr = Z_OK;
            zenoh::Config config = zenoh::Config::create_default(&cerr);
            if (cerr != Z_OK)
                return Status::error(cerr, "zenoh default config failed");
            config.insert_json5("scouting/multicast/enabled", cfg.multicast_scouting ? "true" : "false", &cerr);
            config.insert_json5("mode", cfg.mode == "router" ? "router" : (cfg.mode == "client" ? "client" : "peer"), &cerr);
            if (!cfg.listen.empty())
                config.insert_json5("listen/endpoints", std::string("[\"") + cfg.listen + "\"]", &cerr);
            if (!cfg.connect.empty())
            {
                std::string arr = "[";
                for (size_t i = 0; i < cfg.connect.size(); ++i)
                {
                    if (i) arr += ",";
                    arr += "\"" + cfg.connect[i] + "\"";
                }
                arr += "]";
                config.insert_json5("connect/endpoints", arr, &cerr);
            }
            if (!cfg.name.empty())
                config.insert_json5("name", std::string("\"") + cfg.name + "\"", &cerr);

            auto impl = std::make_unique<Impl>();
            zenoh::ZResult err = Z_OK;
            impl->session = std::make_unique<zenoh::Session>(std::move(config), zenoh::Session::SessionOptions::create_default(), &err);
            if (!impl->session || err != Z_OK)
                return Status::error(err, "zenoh open failed");
            impl_ = std::move(impl);
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return Status::error(1, std::string("zenoh open exception: ") + e.what());
        }
    }

    void Session::close() { impl_.reset(); }
    std::string Session::info() const
    {
        if (!impl_ || !impl_->session)
            return "closed";
        try
        {
            return std::string("zid=") + impl_->session->get_zid().to_string();
        }
        catch (...)
        {
            return "open";
        }
    }

    size_t Session::peerCount() const
    {
        if (!impl_ || !impl_->session)
            return 0;
        try
        {
            zenoh::ZResult err = Z_OK;
            auto peers = impl_->session->get_peers_z_id(&err);
            auto routers = impl_->session->get_routers_z_id(&err);
            return peers.size() + routers.size();
        }
        catch (...)
        {
            return 0;
        }
    }

    SessionConfig Session::peerLoopback()
    {
        SessionConfig c;
        c.mode = "peer";
        c.multicast_scouting = false;
        c.listen = "tcp/127.0.0.1:7447";
        return c;
    }

    // ============================================================
    // Publisher
    // ============================================================
    struct Publisher::Impl
    {
        std::unique_ptr<zenoh::Publisher> pub;
        std::unique_ptr<zenoh::MatchingListener<void>> listener;
        std::atomic<int> subscribers{0};
        std::atomic<bool> tracking{false};
    };

    Publisher::Publisher() = default;
    Publisher::~Publisher() { undeclare(); }
    Publisher::Publisher(Publisher &&o) noexcept : impl_(std::move(o.impl_)), key_(std::move(o.key_)) {}
    Publisher &Publisher::operator=(Publisher &&o) noexcept
    {
        if (this != &o)
        {
            undeclare();
            impl_ = std::move(o.impl_);
            key_ = std::move(o.key_);
        }
        return *this;
    }

    Status Publisher::declare(Session &session, const std::string &key, Qos qos)
    {
        undeclare();
        if (!session.raw() || !session.raw()->session)
            return Status::error(1, "session not open");
        try
        {
            auto *zs = session.raw()->session.get();
            zenoh::KeyExpr ke(key);
            zenoh::Session::PublisherOptions opts;
            opts.congestion_control = congestionOf(qos);
            opts.priority = priorityOf(qos);
            auto impl = std::make_unique<Impl>();
            zenoh::ZResult err = Z_OK;
            impl->pub = std::make_unique<zenoh::Publisher>(zs->declare_publisher(ke, std::move(opts), &err));
            if (err != Z_OK)
                return Status::error(err, "declare publisher failed: " + key);
#if defined(Z_FEATURE_MATCHING) && Z_FEATURE_MATCHING == 1
            // matching 通告：首个订阅者出现 / 最后一个消失时更新（懒加载依据）。
            // 注意：它只给出"有没有"（0/1），不是精确计数；Preview 懒加载只需要这个。
            impl->subscribers.store(0);
            zenoh::ZResult merr = Z_OK;
            std::atomic<int> *sub = &impl->subscribers;
            auto listener = impl->pub->declare_matching_listener(
                [sub](const zenoh::MatchingStatus &st) { sub->store(st.matching ? 1 : 0); }, []() {}, &merr);
            if (merr == Z_OK)
            {
                impl->listener = std::make_unique<zenoh::MatchingListener<void>>(std::move(listener));
                impl->tracking.store(true);
            }
#endif
            impl_ = std::move(impl);
            key_ = key;
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return Status::error(1, std::string("declare publisher exception: ") + e.what());
        }
    }

    void Publisher::undeclare()
    {
        if (impl_)
        {
            if (impl_->listener)
            {
                zenoh::ZResult err = Z_OK;
                std::move(*impl_->listener).undeclare(&err);
                impl_->listener.reset();
            }
            if (impl_->pub)
            {
                zenoh::ZResult err = Z_OK;
                std::move(*impl_->pub).undeclare(&err);
                impl_->pub.reset();
            }
            impl_.reset();
        }
    }

    bool Publisher::put(const uint8_t *data, size_t size)
    {
        if (!impl_ || !impl_->pub)
            return false;
        try
        {
            // 注意：必须用左值 vector 走拷贝构造；zenoh-cpp 的 Bytes(vector&&) 在 /permissive- 下编译失败
            const std::vector<uint8_t> v(data, data + size);
            zenoh::Bytes bytes(v);
            zenoh::ZResult err = Z_OK;
            impl_->pub->put(std::move(bytes), zenoh::Publisher::PutOptions::create_default(), &err);
            return err == Z_OK;
        }
        catch (...)
        {
            return false;
        }
    }

    int Publisher::subscriberCount() const { return impl_ ? impl_->subscribers.load() : 0; }
    bool Publisher::hasSubscriberTracking() const { return impl_ && impl_->tracking.load(); }

    // ============================================================
    // Subscriber
    // ============================================================
    struct Subscriber::Impl
    {
        std::unique_ptr<zenoh::Subscriber<void>> sub;
    };

    Subscriber::Subscriber() = default;
    Subscriber::~Subscriber() { undeclare(); }
    Subscriber::Subscriber(Subscriber &&o) noexcept : impl_(std::move(o.impl_)) {}
    Subscriber &Subscriber::operator=(Subscriber &&o) noexcept
    {
        if (this != &o)
        {
            undeclare();
            impl_ = std::move(o.impl_);
        }
        return *this;
    }

    Status Subscriber::declare(Session &session, const std::string &key, BytesCallback on_bytes, DropCallback on_drop)
    {
        undeclare();
        if (!session.raw() || !session.raw()->session)
            return Status::error(1, "session not open");
        try
        {
            auto *zs = session.raw()->session.get();
            zenoh::KeyExpr ke(key);
            auto impl = std::make_unique<Impl>();
            auto cb = [on_bytes](const zenoh::Sample &sample) {
                const auto &payload = sample.get_payload();
                const std::vector<uint8_t> v = payload.as_vector();
                on_bytes(std::string(sample.get_keyexpr().as_string_view()), v.data(), v.size());
            };
            auto drop = [on_drop]() {
                if (on_drop)
                    on_drop();
            };
            zenoh::ZResult err = Z_OK;
            auto sub = zs->declare_subscriber(ke, std::move(cb), std::move(drop),
                                              zenoh::Session::SubscriberOptions::create_default(), &err);
            if (err != Z_OK)
                return Status::error(err, "declare subscriber failed: " + key);
            impl->sub = std::make_unique<zenoh::Subscriber<void>>(std::move(sub));
            impl_ = std::move(impl);
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return Status::error(1, std::string("declare subscriber exception: ") + e.what());
        }
    }

    void Subscriber::undeclare()
    {
        if (impl_ && impl_->sub)
        {
            zenoh::ZResult err = Z_OK;
            std::move(*impl_->sub).undeclare(&err);
            impl_->sub.reset();
        }
        impl_.reset();
    }

    // ============================================================
    // Queryable
    // ============================================================
    struct Queryable::Impl
    {
        std::unique_ptr<zenoh::Queryable<void>> q;
    };

    Queryable::Queryable() = default;
    Queryable::~Queryable() { undeclare(); }
    Queryable::Queryable(Queryable &&o) noexcept : impl_(std::move(o.impl_)) {}
    Queryable &Queryable::operator=(Queryable &&o) noexcept
    {
        if (this != &o)
        {
            undeclare();
            impl_ = std::move(o.impl_);
        }
        return *this;
    }

    Status Queryable::declare(Session &session, const std::string &key, QueryCallback on_query, DropCallback on_drop)
    {
        undeclare();
        if (!session.raw() || !session.raw()->session)
            return Status::error(1, "session not open");
        try
        {
            auto *zs = session.raw()->session.get();
            zenoh::KeyExpr ke(key);
            auto impl = std::make_unique<Impl>();
            auto cb = [this, on_query](const zenoh::Query &q) {
                QueryRequest req;
                req.key = std::string(q.get_keyexpr().as_string_view());
                req.parameters = std::string(q.get_parameters());
                if (auto p = q.get_payload())
                    req.payload = p->get().as_vector();
                req.native = reinterpret_cast<void *>(const_cast<zenoh::Query *>(&q));
                QueryReply reply(*this, req);
                try
                {
                    on_query(req, reply);
                }
                catch (const std::exception &e)
                {
                    reply.replyError(e.what());
                }
            };
            auto drop = [on_drop]() {
                if (on_drop)
                    on_drop();
            };
            zenoh::ZResult err = Z_OK;
            auto q = zs->declare_queryable(ke, std::move(cb), std::move(drop),
                                           zenoh::Session::QueryableOptions::create_default(), &err);
            if (err != Z_OK)
                return Status::error(err, "declare queryable failed: " + key);
            impl->q = std::make_unique<zenoh::Queryable<void>>(std::move(q));
            impl_ = std::move(impl);
            return Status::Ok();
        }
        catch (const std::exception &e)
        {
            return Status::error(1, std::string("declare queryable exception: ") + e.what());
        }
    }

    void Queryable::undeclare()
    {
        if (impl_ && impl_->q)
        {
            zenoh::ZResult err = Z_OK;
            std::move(*impl_->q).undeclare(&err);
            impl_->q.reset();
        }
        impl_.reset();
    }

    void Queryable::reply(const QueryRequest &req, const std::string &key, const std::vector<uint8_t> &payload)
    {
        if (!impl_ || !impl_->q || !req.native)
            return;
        try
        {
            auto *q = reinterpret_cast<zenoh::Query *>(req.native);
            const std::vector<uint8_t> v(payload);
            zenoh::Bytes bytes(v);
            zenoh::KeyExpr ke(key);
            zenoh::ZResult err = Z_OK;
            q->reply(ke, std::move(bytes), zenoh::Query::ReplyOptions::create_default(), &err);
            (void)err;
        }
        catch (...)
        {
        }
    }

    QueryReply::QueryReply(Queryable &q, const QueryRequest &req) : q_(q), req_(req) {}
    void QueryReply::replyBytes(const std::string &key, const std::vector<uint8_t> &payload) { q_.reply(req_, key, payload); }
    void QueryReply::replyJson(const std::string &key, const std::string &json)
    {
        q_.reply(req_, key, std::vector<uint8_t>(json.begin(), json.end()));
    }
    void QueryReply::replyError(const std::string &message) { replyJson(req_.key, std::string("{\"error\":\"") + message + "\"}"); }

    // ============================================================
    // query()
    // ============================================================
    bool query(Session &session, const std::string &key, const std::string &parameters,
               std::vector<QueryReplyItem> &out, std::chrono::milliseconds timeout, std::string *err,
               const std::vector<uint8_t> *payload)
    {
        out.clear();
        if (!session.raw() || !session.raw()->session)
        {
            if (err) *err = "session not open";
            return false;
        }
        try
        {
            auto *zs = session.raw()->session.get();
            zenoh::KeyExpr ke(key);
            std::mutex mtx;
            std::condition_variable cv;
            bool done = false;
            zenoh::Session::GetOptions opts;
            opts.timeout_ms = static_cast<uint64_t>(timeout.count());
            if (payload)
            {
                // Bytes(vector&&) 在 /permissive- 下编译失败（见 C6 记录），用左值拷贝构造
                std::vector<uint8_t> copy = *payload;
                opts.payload = zenoh::Bytes(copy);
            }
            zenoh::ZResult zerr = Z_OK;
            zs->get(
                ke, parameters,
                [&](zenoh::Reply &r) {
                    std::lock_guard<std::mutex> lk(mtx);
                    if (r.is_ok())
                    {
                        auto &s = r.get_ok();
                        QueryReplyItem item;
                        item.key = std::string(s.get_keyexpr().as_string_view());
                        item.payload = s.get_payload().as_vector();
                        out.push_back(std::move(item));
                    }
                },
                [&]() {
                    std::lock_guard<std::mutex> lk(mtx);
                    done = true;
                    cv.notify_all();
                },
                std::move(opts), &zerr);
            if (zerr != Z_OK)
            {
                if (err) *err = "zenoh get failed";
                return false;
            }
            std::unique_lock<std::mutex> lk(mtx);
            // get() 在 zenoh-cpp 里是阻塞的（回调在当前线程收齐后才返回），这里再做一次保险等待
            if (!done)
                cv.wait_for(lk, timeout, [&] { return done; });
            return !out.empty();
        }
        catch (const std::exception &e)
        {
            if (err) *err = e.what();
            return false;
        }
    }

    std::string cameraKey(const std::string &sn, const std::string &leaf) { return "pv/cameras/" + sn + "/" + leaf; }
} // namespace pv::zenoh_io
