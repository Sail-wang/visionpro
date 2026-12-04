// SLAM 单元：BoundedQueue 丢弃策略、TagMap 加载、EKF tag 位姿更新收敛
#include "slam/bounded_queue.h"
#include "slam/ekf_localizer.h"
#include "slam/tag_map.h"
#include "libs/wire/wire.h"

using pv::wire::TagObservation;

#include <cmath>

#include <gtest/gtest.h>

using namespace pv::slam;
using Eigen::Isometry3d;
using Eigen::Vector3d;

namespace
{
    Isometry3d iso(double x, double y, double z, double yaw = 0)
    {
        Isometry3d T = Isometry3d::Identity();
        T.translation() = Vector3d(x, y, z);
        T.linear() = Eigen::AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
        return T;
    }

    TagObservation makeTagObs(int id, const Isometry3d &T_tag_cam)
    {
        TagObservation t{};
        t.tag_id = static_cast<uint32_t>(id);
        const Eigen::Quaterniond q(T_tag_cam.linear());
        t.t[0] = static_cast<float>(T_tag_cam.translation().x());
        t.t[1] = static_cast<float>(T_tag_cam.translation().y());
        t.t[2] = static_cast<float>(T_tag_cam.translation().z());
        t.q[0] = static_cast<float>(q.x());
        t.q[1] = static_cast<float>(q.y());
        t.q[2] = static_cast<float>(q.z());
        t.q[3] = static_cast<float>(q.w());
        return t;
    }

    TagMap threeTagMap()
    {
        TagMap m;
        const std::string yaml = R"(
version: 1
coordinate_system: field
tags:
  - { id: 0, family: tag36h11, size_m: 0.1651, x: 0.0, y: 0.0, z: 1.0, roll: 0, pitch: 0, yaw: 0 }
  - { id: 1, family: tag36h11, size_m: 0.1651, x: 2.0, y: 0.0, z: 1.0, roll: 0, pitch: 0, yaw: 0 }
  - { id: 2, family: tag36h11, size_m: 0.1651, x: 0.0, y: 3.0, z: 1.0, roll: 0, pitch: 0, yaw: 1.5708 }
)";
        EXPECT_TRUE(m.loadString(yaml).ok());
        return m;
    }
} // namespace

TEST(BoundedQueueTest, DropsOldestWhenFull)
{
    BoundedQueue<int> q(2, DropPolicy::DropOldest);
    EXPECT_TRUE(q.push(1));
    EXPECT_TRUE(q.push(2));
    EXPECT_TRUE(q.push(3));
    EXPECT_EQ(q.dropped(), 1u);
    int v = 0;
    ASSERT_TRUE(q.pop(v, std::chrono::milliseconds(10)));
    EXPECT_EQ(v, 2);
    ASSERT_TRUE(q.pop(v, std::chrono::milliseconds(10)));
    EXPECT_EQ(v, 3);
    EXPECT_FALSE(q.pop(v, std::chrono::milliseconds(10)));
}

TEST(BoundedQueueTest, RejectsNewestWhenFull)
{
    BoundedQueue<int> q(1, DropPolicy::RejectNewest);
    EXPECT_TRUE(q.push(1));
    EXPECT_FALSE(q.push(2));
    EXPECT_EQ(q.rejected(), 1u);
    int v = 0;
    ASSERT_TRUE(q.pop(v, std::chrono::milliseconds(10)));
    EXPECT_EQ(v, 1);
}

TEST(TagMapTest, LoadsYamlAndFindsById)
{
    TagMap m = threeTagMap();
    ASSERT_EQ(m.size(), 3u);
    const TagPose *t2 = m.find(2);
    ASSERT_NE(t2, nullptr);
    EXPECT_NEAR(t2->pose.translation().y(), 3.0, 1e-9);
    // yaw = π/2：tag 法向 (x 轴) 转到 y 轴
    const Vector3d n = t2->pose.linear().col(0);
    EXPECT_NEAR(n.y(), 1.0, 1e-3);
    EXPECT_EQ(m.find(99), nullptr);
}

TEST(EkfTest, TagUpdatesConvergeToTruePose)
{
    TagMap map = threeTagMap();
    EkfConfig cfg;
    cfg.sigma_tag_pos = 0.01;
    cfg.sigma_tag_rot = 0.01;
    EkfLocalizer ekf(cfg);
    // 真值：base 在 (1, 1, 0)，yaw = 0.3；相机与 base 同轴（外参单位）
    const Isometry3d T_wb = iso(1.0, 1.0, 0.0, 0.3);
    ekf.reset(iso(0.0, 0.0, 0.0, 0.0)); // 刻意偏离真值
    TagArrayObs obs;
    obs.clock_valid = true;
    for (int iter = 0; iter < 20; ++iter)
    {
        obs.tags.clear();
        for (int id = 0; id < 3; ++id)
        {
            // T_tag_cam = inv(T_wb) · L
            const Isometry3d T_tag_cam = T_wb.inverse() * map.find(id)->pose;
            obs.tags.push_back(makeTagObs(id, T_tag_cam));
        }
        const TagUpdateResult r = ekf.updateTags(obs, map, Isometry3d::Identity());
        EXPECT_EQ(r.used, 3);
        EXPECT_EQ(r.gated, 0);
    }
    const auto &s = ekf.state();
    EXPECT_LT((s.T_wb.translation() - T_wb.translation()).norm(), 1e-3);
    const Eigen::AngleAxisd err(T_wb.linear().transpose() * s.T_wb.linear());
    EXPECT_LT(err.angle(), 1e-3);
    // 协方差收缩
    const auto C = ekf.poseCovariance();
    EXPECT_LT(C(0, 0), 1e-4);
}

TEST(EkfTest, GatesOutliersAndSkipsUnknownTags)
{
    TagMap map = threeTagMap();
    EkfLocalizer ekf;
    const Isometry3d T_wb = iso(1.0, 1.0, 0.0, 0.0);
    ekf.reset(T_wb);
    TagArrayObs obs;
    obs.tags.push_back(makeTagObs(0, T_wb.inverse() * map.find(0)->pose));    // 正常
    obs.tags.push_back(makeTagObs(1, iso(5.0, 5.0, 1.0)));                     // 与真值严重不符 → 门控
    obs.tags.push_back(makeTagObs(42, iso(0.0, 0.0, 1.0)));                    // 地图里没有 → 跳过
    const TagUpdateResult r = ekf.updateTags(obs, map, Isometry3d::Identity());
    EXPECT_EQ(r.used, 1);
    EXPECT_EQ(r.gated, 1);
    EXPECT_EQ(r.unknown_tag, 1);
}

TEST(EkfTest, ImuPropagatesPositionUnderConstantAcceleration)
{
    EkfLocalizer ekf;
    ekf.reset(Isometry3d::Identity());
    // 静止时加速度计读到 +g（机体 z 向上）；去掉重力后应不动
    for (int i = 1; i <= 100; ++i)
    {
        ImuSample s;
        s.stamp_ns = static_cast<int64_t>(i) * 10000000; // 100 Hz
        s.lin_acc[2] = 9.80665;
        ekf.propagateImu(s);
    }
    EXPECT_LT(ekf.state().T_wb.translation().norm(), 1e-6);
    EXPECT_LT(ekf.state().v.norm(), 1e-6);
}
