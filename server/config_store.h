#pragma once
#ifndef PV_SERVER_CONFIG_STORE_H
#define PV_SERVER_CONFIG_STORE_H

// ============================================================
// ConfigStore（40-server.md §3）：配置唯一写入者。
//   * config/photonvision.yaml，YAML 文本保存；读出时同时给 JSON（给前端 / 下发）
//   * 原子写：*.tmp → flush → rename；写前备份 *.bak
//   * revision 单调递增；PUT 需要 If-Match 匹配（否则 409）
//   * 历史：config/history/<revision>.yaml，保留 20 个
//   * 校验：serial 唯一、alias 唯一、每相机管线 ≤3 且 name 唯一、preview ≤1
// ============================================================

#include <mutex>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "core/common/status.h"

namespace pv::server
{
    struct ConfigStoreStats
    {
        uint64_t revision = 0;
        std::string path;
        bool loaded = false;
        std::string last_error;
    };

    class ConfigStore
    {
    public:
        ConfigStore(std::string path, std::string history_dir);

        // 启动：加载；失败 → 默认配置 + 只读标记（页面显示错误）
        Status load();
        bool readOnly() const { return read_only_; }

        uint64_t revision() const;
        nlohmann::json json() const;   // 当前配置（JSON）
        std::string yaml() const;      // 当前配置（YAML 文本）
        ConfigStoreStats stats() const;

        // 全量替换：expected_revision != 当前 → 返回 409 语义错误（code=409）
        // 先校验 → 原子写 → 历史 → revision+1
        Status replace(const nlohmann::json &new_config, uint64_t expected_revision, std::string *err_detail);

        // 局部更新（合并 cameras[i] 字段等）的便捷：读 → 改 → replace
        nlohmann::json defaultConfig() const;

        std::vector<uint64_t> history() const;

    private:
        Status validate(const nlohmann::json &j, std::string *err) const;
        Status writeAtomic(const std::string &path, const std::string &text) const;
        void pruneHistory() const;

        mutable std::mutex mtx_;
        std::string path_;
        std::string history_dir_;
        nlohmann::json doc_;
        uint64_t revision_ = 0;
        bool read_only_ = false;
        std::string last_error_;
    };
} // namespace pv::server

#endif // PV_SERVER_CONFIG_STORE_H
