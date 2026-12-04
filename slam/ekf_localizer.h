#pragma once
#ifndef PV_SLAM_EKF_LOCALIZER_H
#define PV_SLAM_EKF_LOCALIZER_H

// ============================================================
// 误差状态 EKF（30-slam.md §6.4 降级路径，也是 v1 默认估计器）
//
//   名义状态：T_wb（base 在 map 系的位姿）、v（map 系速度）、b_a、b_g
//   误差状态 δx（15）：δp, δθ, δv, δb_a, δb_g
//   传播：IMU 积分（中值法），P 按 F·P·Fᵀ + G·Q·Gᵀ
//   更新：tag 观测 → 相机在 map 系的位姿测量 z = L_m · inv(T_tag_cam)（6 维：位置 + 旋转向量）
//         H = [I 0 0 0 0] 经外参链变换；马氏距离剔外点
//   里程计：作为速度观测（twist 的线速度部分），不做位姿观测（避免两次积分漂移叠加）
// ============================================================

#include <Eigen/Dense>

#include "slam/measurement.h"
#include "slam/tag_map.h"

namespace pv::slam
{
    struct EkfConfig
    {
        double sigma_pos0 = 1.0;        // 初始位置标准差（m）
        double sigma_rot0 = 0.5;        // 初始姿态标准差（rad）
        double sigma_vel0 = 1.0;        // 初始速度标准差（m/s）
        double sigma_ba0 = 0.1;         // 初始加速度计零偏（m/s²）
        double sigma_bg0 = 0.05;        // 初始陀螺零偏（rad/s）
        double sigma_acc = 0.2;         // 加速度计噪声密度
        double sigma_gyr = 0.02;        // 陀螺噪声密度
        double sigma_ba_rw = 1e-4;      // 零偏随机游走
        double sigma_bg_rw = 1e-5;
        double sigma_tag_pos = 0.02;    // tag 位姿测量位置噪声（m），与观测协方差取 max
        double sigma_tag_rot = 0.02;    // tag 位姿测量旋转噪声（rad）
        double sigma_odom_vel = 0.1;    // 里程计速度噪声
        double mahalanobis_gate = 9.0;  // χ²(6) 0.1% ≈ 22.5；这里用 9（偏严，剔粗差）
        double clock_invalid_inflate = 10.0; // clock_valid=false 的观测 σ 放大倍数
    };

    struct EkfState
    {
        Eigen::Isometry3d T_wb = Eigen::Isometry3d::Identity();
        Eigen::Vector3d v = Eigen::Vector3d::Zero();
        Eigen::Vector3d b_a = Eigen::Vector3d::Zero();
        Eigen::Vector3d b_g = Eigen::Vector3d::Zero();
        Eigen::Matrix<double, 15, 15> P = Eigen::Matrix<double, 15, 15>::Identity();
        bool initialized = false;
    };

    struct TagUpdateResult
    {
        int used = 0;
        int gated = 0;
        int unknown_tag = 0;
    };

    class EkfLocalizer
    {
    public:
        explicit EkfLocalizer(EkfConfig cfg = {}) : cfg_(cfg) {}

        void reset(const Eigen::Isometry3d &pose = Eigen::Isometry3d::Identity());
        const EkfState &state() const { return x_; }

        // IMU 传播（dt 由相邻样本时间戳差给出；第一包只记录时间）
        void propagateImu(const ImuSample &imu);
        // 里程计：速度观测
        void updateOdom(const OdomSample &odom);
        // tag 数组：每个 tag 一个位姿测量，顺序处理；T_base_cam 为相机→base 外参
        TagUpdateResult updateTags(const TagArrayObs &obs, const TagMap &map, const Eigen::Isometry3d &T_base_cam);
        // 无运动先验时的纯 tag 定位：直接把位姿设为测量值（初始化）
        bool initialized() const { return x_.initialized; }

        Eigen::Matrix<double, 6, 6> poseCovariance() const; // x y z rx ry rz

    private:
        void inject(const Eigen::Matrix<double, 15, 1> &dx);
        Eigen::Matrix<double, 15, 15> propagateCov(double dt, const Eigen::Vector3d &acc, const Eigen::Vector3d &gyr,
                                                   const Eigen::Matrix3d &R) const;

        EkfConfig cfg_;
        EkfState x_;
        int64_t last_imu_ns_ = 0;
    };
} // namespace pv::slam

#endif // PV_SLAM_EKF_LOCALIZER_H
