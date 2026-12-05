#include "server/config_store.h"

#include <algorithm>
#include <filesystem>
#include <functional>
#include <fstream>
#include <sstream>

#include <yaml-cpp/yaml.h>

#include "libs/platform/yaml_json.h"

namespace fs = std::filesystem;

namespace pv::server
{
    namespace
    {
        std::string jsonToYaml(const nlohmann::json &j)
        {
            // json → yaml 节点（递归）
            std::function<YAML::Node(const nlohmann::json &)> conv = [&](const nlohmann::json &v) -> YAML::Node {
                YAML::Node n;
                if (v.is_object())
                {
                    // 必须显式声明类型：默认构造的 Node 是 Null，空对象/空数组会写成 `~`
                    n = YAML::Node(YAML::NodeType::Map);
                    for (auto it = v.begin(); it != v.end(); ++it)
                        n[it.key()] = conv(it.value());
                }
                else if (v.is_array())
                {
                    n = YAML::Node(YAML::NodeType::Sequence);
                    for (const auto &e : v)
                        n.push_back(conv(e));
                }
                else if (v.is_string())
                    n = v.get<std::string>();
                else if (v.is_number_integer())
                    n = v.get<int64_t>();
                else if (v.is_number_unsigned())
                    n = v.get<uint64_t>();
                else if (v.is_number_float())
                    n = v.get<double>();
                else if (v.is_boolean())
                    n = v.get<bool>();
                else if (v.is_null())
                    n = YAML::Node();
                return n;
            };
            YAML::Emitter out;
            out << conv(j);
            return std::string(out.c_str()) + "\n";
        }
    } // namespace

    ConfigStore::ConfigStore(std::string path, std::string history_dir)
        : path_(std::move(path)), history_dir_(std::move(history_dir))
    {
    }

    nlohmann::json ConfigStore::defaultConfig() const
    {
        return nlohmann::json{
            {"version", 1},
            {"zenoh", {{"endpoints", {"tcp/0.0.0.0:7447"}}, {"mode", "router"}}},
            {"cameras", nlohmann::json::array()},
            {"slam", {{"enabled", false}, {"estimator", "ekf"}, {"map", ""}}},
        };
    }

    Status ConfigStore::load()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        read_only_ = false;
        last_error_.clear();
        if (!fs::exists(path_))
        {
            doc_ = defaultConfig();
            revision_ = 1;
            // 首次启动写默认配置
            const Status st = writeAtomic(path_, jsonToYaml(doc_));
            if (!st.ok())
            {
                read_only_ = true;
                last_error_ = st.message;
            }
            return st;
        }
        try
        {
            std::ifstream f(path_);
            std::stringstream ss;
            ss << f.rdbuf();
            doc_ = platform::yamlToJson(ss.str());
            revision_ = doc_.value("revision", 1ULL);
            // 兼容损坏：尝试 .bak
        }
        catch (const std::exception &e)
        {
            last_error_ = e.what();
            const std::string bak = path_ + ".bak";
            if (fs::exists(bak))
            {
                try
                {
                    std::ifstream f(bak);
                    std::stringstream ss;
                    ss << f.rdbuf();
                    doc_ = platform::yamlToJson(ss.str());
                    revision_ = doc_.value("revision", 1ULL);
                    last_error_ = "config corrupted, restored from .bak";
                    return Status::Ok();
                }
                catch (...)
                {
                }
            }
            doc_ = defaultConfig();
            revision_ = 1;
            read_only_ = true;
            return makeError(1, "config load failed: " + last_error_);
        }
        std::string err;
        const Status v = validate(doc_, &err);
        if (!v.ok())
        {
            last_error_ = err;
            read_only_ = true;
            return makeError(1, "config invalid: " + err);
        }
        return Status::Ok();
    }

    uint64_t ConfigStore::revision() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return revision_;
    }

    nlohmann::json ConfigStore::json() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        nlohmann::json j = doc_;
        j["revision"] = revision_;
        return j;
    }

    std::string ConfigStore::yaml() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return jsonToYaml(doc_);
    }

    ConfigStoreStats ConfigStore::stats() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return {revision_, path_, !read_only_, last_error_};
    }

    Status ConfigStore::validate(const nlohmann::json &j, std::string *err) const
    {
        if (!j.is_object())
            return makeError(422, "config must be an object");
        if (!j.contains("cameras") || !j["cameras"].is_array())
            return makeError(422, "cameras must be an array");
        std::vector<std::string> serials, aliases;
        for (const auto &c : j["cameras"])
        {
            if (!c.contains("serial") || !c["serial"].is_string())
                return makeError(422, "camera missing serial");
            const std::string sn = c["serial"].get<std::string>();
            if (std::find(serials.begin(), serials.end(), sn) != serials.end())
            {
                if (err) *err = "duplicate serial " + sn;
                return makeError(422, *err);
            }
            serials.push_back(sn);
            if (c.contains("alias"))
            {
                const std::string al = c["alias"].get<std::string>();
                if (std::find(aliases.begin(), aliases.end(), al) != aliases.end())
                {
                    if (err) *err = "duplicate alias " + al;
                    return makeError(422, *err);
                }
                aliases.push_back(al);
            }
            if (c.contains("pipelines"))
            {
                if (!c["pipelines"].is_array() || c["pipelines"].size() > 3)
                {
                    if (err) *err = "camera " + sn + ": pipelines must be an array with ≤3 entries";
                    return makeError(422, *err);
                }
                std::vector<std::string> names;
                int previews = 0;
                for (const auto &p : c["pipelines"])
                {
                    if (!p.contains("type") || !p.contains("name"))
                    {
                        if (err) *err = "camera " + sn + ": pipeline missing type/name";
                        return makeError(422, *err);
                    }
                    const std::string n = p["name"].get<std::string>();
                    if (std::find(names.begin(), names.end(), n) != names.end())
                    {
                        if (err) *err = "camera " + sn + ": duplicate pipeline name " + n;
                        return makeError(422, *err);
                    }
                    names.push_back(n);
                    if (p["type"].get<std::string>() == "preview")
                        ++previews;
                }
                if (previews > 1)
                {
                    if (err) *err = "camera " + sn + ": at most one preview pipeline";
                    return makeError(422, *err);
                }
            }
        }
        return Status::Ok();
    }

    Status ConfigStore::replace(const nlohmann::json &new_config, uint64_t expected_revision, std::string *err_detail)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (read_only_)
            return makeError(503, "config store is read-only: " + last_error_);
        if (expected_revision != revision_)
            return makeError(409, "revision mismatch: expected " + std::to_string(revision_));
        std::string err;
        const Status v = validate(new_config, &err);
        if (!v.ok())
        {
            if (err_detail) *err_detail = err;
            return v;
        }
        nlohmann::json doc = new_config;
        const uint64_t new_rev = revision_ + 1;
        doc["revision"] = new_rev;
        const std::string text = jsonToYaml(doc);
        // 备份旧文件
        std::error_code ec;
        if (fs::exists(path_))
            fs::copy_file(path_, path_ + ".bak", fs::copy_options::overwrite_existing, ec);
        const Status st = writeAtomic(path_, text);
        if (!st.ok())
            return st;
        // 历史
        if (!history_dir_.empty())
        {
            fs::create_directories(history_dir_, ec);
            std::ofstream hf(fs::path(history_dir_) / (std::to_string(new_rev) + ".yaml"));
            if (hf)
                hf << text;
            pruneHistory();
        }
        doc_ = std::move(doc);
        revision_ = new_rev;
        return Status::Ok();
    }

    std::vector<uint64_t> ConfigStore::history() const
    {
        std::vector<uint64_t> h;
        std::error_code ec;
        if (!fs::exists(history_dir_))
            return h;
        for (const auto &e : fs::directory_iterator(history_dir_, ec))
        {
            if (e.path().extension() == ".yaml")
            {
                try
                {
                    h.push_back(std::stoull(e.path().stem().string()));
                }
                catch (...)
                {
                }
            }
        }
        std::sort(h.begin(), h.end(), std::greater<uint64_t>());
        return h;
    }

    void ConfigStore::pruneHistory() const
    {
        auto h = history();
        for (size_t i = 20; i < h.size(); ++i)
        {
            std::error_code ec;
            fs::remove(fs::path(history_dir_) / (std::to_string(h[i]) + ".yaml"), ec);
        }
    }

    Status ConfigStore::writeAtomic(const std::string &path, const std::string &text) const
    {
        const std::string tmp = path + ".tmp";
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f)
            return makeError(500, "cannot write " + tmp);
        f << text;
        f.flush();
        if (!f.good())
            return makeError(500, "write failed " + tmp);
        f.close();
        std::error_code ec;
        fs::rename(tmp, path, ec);
        if (ec)
        {
            // Windows 上目标存在时 rename 可能失败：先删再改名（原子性由 tmp 保证）
            fs::remove(path, ec);
            fs::rename(tmp, path, ec);
            if (ec)
                return makeError(500, "rename failed: " + ec.message());
        }
        return Status::Ok();
    }
} // namespace pv::server
