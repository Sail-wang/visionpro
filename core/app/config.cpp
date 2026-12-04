#include "config.h"

#include "libs/platform/yaml_json.h"

#include <fstream>
#include <sstream>

#include <yaml-cpp/yaml.h>

namespace pv::core
{
    namespace
    {
        CameraSettings parseSettings(const nlohmann::json &j)
        {
            CameraSettings s;
            if (j.contains("pixel_format")) s.pixel_format = j["pixel_format"].get<std::string>();
            if (j.contains("width")) s.width = j["width"].get<uint32_t>();
            if (j.contains("height")) s.height = j["height"].get<uint32_t>();
            if (j.contains("fps")) s.fps = j["fps"].get<double>();
            if (j.contains("exposure_us")) s.exposure_us = j["exposure_us"].get<double>();
            if (j.contains("gain_db")) s.gain_db = j["gain_db"].get<double>();
            return s;
        }

        Status parseCamera(const nlohmann::json &j, CameraConfig &out)
        {
            if (!j.contains("serial") || !j["serial"].is_string())
                return Status::error(1, "camera missing serial");
            out.camera.serial = j["serial"].get<std::string>();
            out.camera.alias = j.value("alias", out.camera.serial);
            out.camera.vendor = j.value("driver", std::string("hik"));
            out.camera.enabled = j.value("enabled", true);
            if (j.contains("settings") && j["settings"].is_object())
                out.camera.settings = parseSettings(j["settings"]);
            if (j.contains("pipelines") && j["pipelines"].is_array())
            {
                for (const auto &p : j["pipelines"])
                {
                    PipelineDesired pd;
                    pd.type = p.value("type", "");
                    pd.name = p.value("name", pd.type);
                    if (p.contains("config"))
                        pd.config = p["config"];
                    if (pd.type.empty())
                        return Status::error(1, "pipeline missing type on camera " + out.camera.serial);
                    out.pipelines.push_back(std::move(pd));
                }
            }
            if (j.contains("intrinsics"))
                out.intrinsics = j["intrinsics"];
            if (j.contains("extrinsics"))
                out.extrinsics = j["extrinsics"];
            return Status::Ok();
        }
    } // namespace

    Status parseDesiredJson(const nlohmann::json &j, DesiredState &out)
    {
        DesiredState d;
        d.revision = j.value("revision", 0ULL);
        // version 在文档里是数字（version: 1），也兼容字符串
        d.version = j.contains("version") ? (j["version"].is_string() ? j["version"].get<std::string>() : j["version"].dump()) : "1";
        if (j.contains("zenoh"))
            d.zenoh = j["zenoh"];
        if (j.contains("slam"))
            d.slam = j["slam"];
        if (j.contains("cameras") && j["cameras"].is_array())
        {
            for (const auto &c : j["cameras"])
            {
                CameraConfig cc;
                Status st = parseCamera(c, cc);
                if (!st.ok())
                    return st;
                d.cameras.push_back(std::move(cc));
            }
        }
        std::string err;
        Status v = validateDesired(d, &err);
        if (!v.ok())
            return Status::error(v.code, "invalid desired state: " + err);
        out = std::move(d);
        return Status::Ok();
    }

    Status loadDesiredFromYaml(const std::string &path, DesiredState &out, std::string *err_detail)
    {
        try
        {
            // 配置文件既可是 YAML 也可是 JSON（JSON 是 YAML 子集）；统一转成 JSON 再解析
            const nlohmann::json j = platform::yamlToJson(YAML::LoadFile(path));
            return parseDesiredJson(j, out);
        }
        catch (const YAML::Exception &e)
        {
            if (err_detail) *err_detail = e.what();
            return Status::error(1, "yaml parse failed: " + path + ": " + e.what());
        }
        catch (const std::exception &e)
        {
            if (err_detail) *err_detail = e.what();
            return Status::error(1, "config parse failed: " + path + ": " + e.what());
        }
    }

    Status validateDesired(const DesiredState &d, std::string *err_detail)
    {
        std::vector<std::string> serials, aliases;
        for (const auto &c : d.cameras)
        {
            if (c.camera.serial.empty())
            {
                if (err_detail) *err_detail = "empty serial";
                return Status::error(1, "empty serial");
            }
            for (const auto &s : serials)
                if (s == c.camera.serial)
                {
                    if (err_detail) *err_detail = "duplicate serial " + s;
                    return Status::error(1, "duplicate serial " + s);
                }
            for (const auto &a : aliases)
                if (a == c.camera.alias)
                {
                    if (err_detail) *err_detail = "duplicate alias " + a;
                    return Status::error(1, "duplicate alias " + a);
                }
            serials.push_back(c.camera.serial);
            aliases.push_back(c.camera.alias);

            if (c.pipelines.size() > 3)
            {
                if (err_detail) *err_detail = "too many pipelines on " + c.camera.serial;
                return Status::error(1, "more than 3 pipelines on " + c.camera.serial);
            }
            std::vector<std::string> names;
            int previews = 0;
            for (const auto &p : c.pipelines)
            {
                if (p.type != "preview" && p.type != "apriltag" && p.type != "calibration")
                {
                    if (err_detail) *err_detail = "unknown pipeline type " + p.type;
                    return Status::error(1, "unknown pipeline type " + p.type);
                }
                if (p.type == "preview")
                    ++previews;
                for (const auto &n : names)
                    if (n == p.name)
                    {
                        if (err_detail) *err_detail = "duplicate pipeline name " + n;
                        return Status::error(1, "duplicate pipeline name " + n);
                    }
                names.push_back(p.name);
            }
            if (previews > 1)
            {
                if (err_detail) *err_detail = "more than one preview on " + c.camera.serial;
                return Status::error(1, "more than one preview on " + c.camera.serial);
            }
        }
        return Status::Ok();
    }

    nlohmann::json desiredToJson(const DesiredState &d)
    {
        nlohmann::json j;
        j["revision"] = d.revision;
        j["version"] = d.version;
        j["zenoh"] = d.zenoh;
        j["slam"] = d.slam;
        nlohmann::json cams = nlohmann::json::array();
        for (const auto &c : d.cameras)
        {
            nlohmann::json cj;
            cj["serial"] = c.camera.serial;
            cj["alias"] = c.camera.alias;
            cj["driver"] = c.camera.vendor;
            cj["enabled"] = c.camera.enabled;
            nlohmann::json s = nlohmann::json::object();
            if (c.camera.settings.pixel_format) s["pixel_format"] = *c.camera.settings.pixel_format;
            if (c.camera.settings.width) s["width"] = *c.camera.settings.width;
            if (c.camera.settings.height) s["height"] = *c.camera.settings.height;
            if (c.camera.settings.fps) s["fps"] = *c.camera.settings.fps;
            if (c.camera.settings.exposure_us) s["exposure_us"] = *c.camera.settings.exposure_us;
            if (c.camera.settings.gain_db) s["gain_db"] = *c.camera.settings.gain_db;
            cj["settings"] = s;
            nlohmann::json ps = nlohmann::json::array();
            for (const auto &p : c.pipelines)
                ps.push_back({{"type", p.type}, {"name", p.name}, {"config", p.config}});
            cj["pipelines"] = ps;
            cj["intrinsics"] = c.intrinsics;
            cj["extrinsics"] = c.extrinsics;
            cams.push_back(std::move(cj));
        }
        j["cameras"] = cams;
        return j;
    }

    CoreOptions parseCoreOptions(int argc, char **argv)
    {
        CoreOptions o;
        for (int i = 1; i < argc; ++i)
        {
            const std::string a = argv[i];
            auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
            if (a == "--config") o.config_path = next();
            else if (a == "--cache-dir") o.cache_dir = next();
            else if (a == "--zenoh-config") o.zenoh_config = next();
            else if (a == "--listen") o.listen = next();
            else if (a == "--connect") o.connect = next();
            else if (a == "--mode") o.mode = next();
            else if (a == "--standalone") o.standalone = true;
            else if (a == "--no-scouting") o.no_scouting = true;
            else if (a == "--slots") o.hub_slots = static_cast<unsigned>(std::stoi(next()));
            else if (a == "--buffers") o.buffers = static_cast<unsigned>(std::stoi(next()));
            else if (a == "--seconds") o.seconds = std::stod(next());
            else if (a == "--sn") o.sns.push_back(next());
            else if (a == "--preview") o.with_preview = true;
            else if (a == "--tags") o.with_tags = true;
        else if (a == "--calib") o.with_calib = true;
        }
        return o;
    }
} // namespace pv::core
