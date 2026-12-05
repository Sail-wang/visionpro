// ConfigStore：校验、revision 单调、If-Match 冲突、原子写与历史
#include "server/config_store.h"

#include <filesystem>

#include <gtest/gtest.h>

using namespace pv::server;
namespace fs = std::filesystem;

namespace
{
    const char *kTempDir = "build/test_cfgstore";
    struct Tmp
    {
        Tmp() { fs::remove_all(kTempDir); fs::create_directories(kTempDir); }
        ~Tmp() { fs::remove_all(kTempDir); }
    };
    nlohmann::json oneCamera()
    {
        return nlohmann::json{{"version", 1},
                              {"cameras", nlohmann::json::array({{{"serial", "SN1"}, {"alias", "a"}, {"pipelines", nlohmann::json::array({{{"type", "apriltag"}, {"name", "tags"}}})}}})}};
    }
} // namespace

TEST(ConfigStoreTest, CreatesDefaultAndRejectsBadRevision)
{
    Tmp t;
    ConfigStore cfg(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
    ASSERT_TRUE(cfg.load().ok());
    EXPECT_EQ(cfg.revision(), 1u);
    EXPECT_TRUE(fs::exists(std::string(kTempDir) + "/p.yaml"));
    std::string err;
    EXPECT_EQ(cfg.replace(oneCamera(), 99, &err).code, 409);
    EXPECT_EQ(cfg.revision(), 1u);
}

TEST(ConfigStoreTest, DefaultConfigRoundTripsThroughDisk)
{
    // 空的 cameras 数组必须写成 `[]` 而不是 `~`，否则第二次启动会校验失败进只读模式。
    Tmp t;
    {
        ConfigStore cfg(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
        ASSERT_TRUE(cfg.load().ok());
    }
    ConfigStore cfg2(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
    ASSERT_TRUE(cfg2.load().ok());
    ASSERT_TRUE(cfg2.json()["cameras"].is_array());
    EXPECT_TRUE(cfg2.json()["cameras"].empty());
    EXPECT_FALSE(cfg2.readOnly());
}

TEST(ConfigStoreTest, ValidatesAndWritesHistory)
{
    Tmp t;
    ConfigStore cfg(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
    ASSERT_TRUE(cfg.load().ok());
    std::string err;
    // 重复 serial
    nlohmann::json dup = oneCamera();
    dup["cameras"].push_back(dup["cameras"][0]);
    EXPECT_EQ(cfg.replace(dup, 1, &err).code, 422);
    EXPECT_NE(err.find("duplicate serial"), std::string::npos);
    // 两个 preview
    nlohmann::json pv = oneCamera();
    pv["cameras"][0]["pipelines"].push_back({{"type", "preview"}, {"name", "p2"}});
    pv["cameras"][0]["pipelines"].push_back({{"type", "preview"}, {"name", "p3"}});
    EXPECT_EQ(cfg.replace(pv, 1, &err).code, 422);
    // 正常
    ASSERT_TRUE(cfg.replace(oneCamera(), 1, &err).ok());
    EXPECT_EQ(cfg.revision(), 2u);
    EXPECT_EQ(cfg.json()["cameras"].size(), 1u);
    EXPECT_TRUE(fs::exists(std::string(kTempDir) + "/history/2.yaml"));
    EXPECT_TRUE(fs::exists(std::string(kTempDir) + "/p.yaml.bak"));
    // 重新加载：revision 与内容保持，浮点不丢精度
    ConfigStore cfg2(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
    ASSERT_TRUE(cfg2.load().ok());
    EXPECT_EQ(cfg2.revision(), 2u);
    nlohmann::json f = cfg2.json();
    f["cameras"][0]["pipelines"][0]["config"] = {{"tag_size_m", 0.1651}};
    ASSERT_TRUE(cfg2.replace(f, 2, &err).ok());
    ConfigStore cfg3(std::string(kTempDir) + "/p.yaml", std::string(kTempDir) + "/history");
    ASSERT_TRUE(cfg3.load().ok());
    EXPECT_DOUBLE_EQ(cfg3.json()["cameras"][0]["pipelines"][0]["config"]["tag_size_m"].get<double>(), 0.1651);
}
