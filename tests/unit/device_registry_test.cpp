#include "core/discovery/device_registry.h"

#include <gtest/gtest.h>

using namespace pv::core;

namespace
{
    DeviceInfo dev(const std::string &sn, const std::string &model = "MV-CA013-A0UC")
    {
        DeviceInfo d;
        d.serial = sn;
        d.model = model;
        d.transport = "usb3";
        return d;
    }
} // namespace

TEST(DeviceRegistryTest, AddedThenRemovedThenReconnected)
{
    DeviceRegistry r;
    auto e = r.update({dev("A"), dev("B")}, 100);
    ASSERT_EQ(e.size(), 2u);
    EXPECT_EQ(e[0].kind, DiscoveryKind::Added);
    EXPECT_EQ(r.size(), 2u);
    EXPECT_EQ(r.presentCount(), 2u);

    e = r.update({dev("A")}, 200);
    ASSERT_EQ(e.size(), 1u);
    EXPECT_EQ(e[0].kind, DiscoveryKind::Removed);
    EXPECT_EQ(e[0].info.serial, "B");
    EXPECT_EQ(r.size(), 2u) << "removed 不删表项";
    EXPECT_EQ(r.presentCount(), 1u);

    e = r.update({dev("A"), dev("B")}, 300);
    ASSERT_EQ(e.size(), 1u);
    EXPECT_EQ(e[0].kind, DiscoveryKind::Reconnected);
    EXPECT_EQ(e[0].info.serial, "B");

    auto b = r.find("B");
    ASSERT_TRUE(b.has_value());
    EXPECT_TRUE(b->present);
    EXPECT_EQ(b->first_seen_ns, 100u);
    EXPECT_EQ(b->last_seen_ns, 300u);
    EXPECT_FALSE(r.find("C").has_value());
}

TEST(DeviceRegistryTest, UpdateKeepsKnownFieldsWhenEmpty)
{
    DeviceRegistry r;
    r.update({dev("A", "ModelX")}, 1);
    auto e = r.update({dev("A", "")}, 2);
    EXPECT_TRUE(e.empty()) << "present→present 不产生事件";
    EXPECT_EQ(r.find("A")->model, "ModelX");
}

TEST(DeviceRegistryTest, IgnoresEmptySerial)
{
    DeviceRegistry r;
    auto e = r.update({dev("")}, 1);
    EXPECT_TRUE(e.empty());
    EXPECT_EQ(r.size(), 0u);
}
