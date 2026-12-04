#pragma once
#ifndef PV_PLATFORM_YAML_JSON_H
#define PV_PLATFORM_YAML_JSON_H

// yaml-cpp Node → nlohmann::json（配置文件既可是 YAML 也可是 JSON；两者都走这里）。
// 标量尽量保类型：!!bool / !!int / !!float；未标类型的按文本判断整数 / 浮点
// （std::stoll("0.1651") 会返回 0，不能用它探测浮点）。

#include <cctype>
#include <string>

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

namespace pv::platform
{
    namespace detail
    {
        inline nlohmann::json yamlNodeToJson(const YAML::Node &n)
        {
            if (n.IsMap())
            {
                nlohmann::json j = nlohmann::json::object();
                for (const auto &kv : n)
                    j[kv.first.as<std::string>()] = yamlNodeToJson(kv.second);
                return j;
            }
            if (n.IsSequence())
            {
                nlohmann::json j = nlohmann::json::array();
                for (const auto &e : n)
                    j.push_back(yamlNodeToJson(e));
                return j;
            }
            if (n.Type() == YAML::NodeType::Null)
                return nlohmann::json();
            if (n.IsScalar())
            {
                const std::string tag = n.Tag();
                const std::string v = n.as<std::string>();
                if (tag == "!!bool") return n.as<bool>();
                if (tag == "!!int") return n.as<int64_t>();
                if (tag == "!!float") return n.as<double>();
                if (v == "true") return true;
                if (v == "false") return false;
                if (v.empty()) return v;
                bool numeric = std::isdigit(static_cast<unsigned char>(v[0])) || v[0] == '-' || v[0] == '+';
                bool dot = false;
                for (size_t i = 1; i < v.size(); ++i)
                {
                    const char ch = v[i];
                    if (ch == '.' || ch == 'e' || ch == 'E') dot = true;
                    else if (!std::isdigit(static_cast<unsigned char>(ch)) && ch != '-' && ch != '+') numeric = false;
                }
                if (numeric)
                {
                    try { return dot ? nlohmann::json(std::stod(v)) : nlohmann::json(std::stoll(v)); }
                    catch (...) {}
                }
                return v;
            }
            return nlohmann::json();
        }
    } // namespace detail

    inline nlohmann::json yamlToJson(const YAML::Node &n) { return detail::yamlNodeToJson(n); }
    inline nlohmann::json yamlToJson(const std::string &text) { return detail::yamlNodeToJson(YAML::Load(text)); }
} // namespace pv::platform

#endif // PV_PLATFORM_YAML_JSON_H
