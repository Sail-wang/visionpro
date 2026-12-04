#include "slam/ekf_localizer.h"

#include <cmath>

namespace pv::slam
{
    namespace
    {
        constexpr double kGravity = 9.80665;
        using StateVec = Eigen::Matrix<double, 15, 1>;
        using StateCov = Eigen::Matrix<double, 15, 15>;
        constexpr double kPi = 3.14159265358979323846;

        Eigen::Matrix3d skew(const Eigen::Vector3d &v)
        {
            Eigen::Matrix3d m;
            m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
            return m;
        }

        // 右雅可比 J_r(φ)
        Eigen::Matrix3d rightJacobian(const Eigen::Vector3d &phi)
        {
            const double th = phi.norm();
            if (th < 1e-9)
                return Eigen::Matrix3d::Identity();
            const Eigen::Matrix3d k = skew(phi);
            return Eigen::Matrix3d::Identity() - (1 - std::cos(th)) / (th * th) * k + (th - std::sin(th)) / (th * th * th) * k * k;
        }
        Eigen::Matrix3d expSO3(const Eigen::Vector3d &phi)
        {
            const double th = phi.norm();
            if (th < 1e-12)
                return Eigen::Matrix3d::Identity() + skew(phi);
            const Eigen::Matrix3d k = skew(phi / th);
            return Eigen::Matrix3d::Identity() + std::sin(th) * k + (1 - std::cos(th)) * k * k;
        }
        Eigen::Vector3d logSO3(const Eigen::Matrix3d &R)
        {
            Eigen::Vector3d w(0, 0, 0);
            const double tr = R.trace();
            if (tr < -1 + 1e-12)
            {
                // 接近 π：取对称轴
                Eigen::Matrix3d A = (R + Eigen::Matrix3d::Identity()) * 0.5;
                for (int i = 0; i < 3; ++i)
                {
                    Eigen::Vector3d c = A.col(i);
                    if (c.norm() > 1e-6)
                    {
                        w = c.normalized() * (c(i) >= 0 ? kPi : -kPi);
                        break;
                    }
                }
                return w;
            }
            const double th = std::acos(std::clamp((tr - 1) / 2, -1.0, 1.0));
            w << R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1);
            if (th < 1e-12)
                return 0.5 * w;
            return w * (th / (2 * std::sin(th)));
        }
        // 从 wire::TagObservation（t[3], q[4] xyzw）构造相机系下 tag 的位姿
        Eigen::Isometry3d tagPoseInCam(const wire::TagObservation &t)
        {
            Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
            T.translation() = Eigen::Vector3d(t.t[0], t.t[1], t.t[2]);
            T.linear() = Eigen::Quaterniond(t.q[3], t.q[0], t.q[1], t.q[2]).normalized().toRotationMatrix();
            return T;
        }
    } // namespace

    void EkfLocalizer::reset(const Eigen::Isometry3d &pose)
    {
        x_ = EkfState{};
        x_.T_wb = pose;
        StateCov P = StateCov::Identity();
        for (int i = 0; i < 3; ++i)
        {
            P(i, i) = cfg_.sigma_pos0 * cfg_.sigma_pos0;
            P(3 + i, 3 + i) = cfg_.sigma_rot0 * cfg_.sigma_rot0;
            P(6 + i, 6 + i) = cfg_.sigma_vel0 * cfg_.sigma_vel0;
            P(9 + i, 9 + i) = cfg_.sigma_ba0 * cfg_.sigma_ba0;
            P(12 + i, 12 + i) = cfg_.sigma_bg0 * cfg_.sigma_bg0;
        }
        x_.P = P;
        x_.initialized = true;
        last_imu_ns_ = 0;
    }

    void EkfLocalizer::propagateImu(const ImuSample &imu)
    {
        if (!x_.initialized)
            reset();
        if (last_imu_ns_ == 0 || imu.stamp_ns <= last_imu_ns_)
        {
            last_imu_ns_ = imu.stamp_ns;
            return;
        }
        const double dt = static_cast<double>(imu.stamp_ns - last_imu_ns_) * 1e-9;
        last_imu_ns_ = imu.stamp_ns;
        const Eigen::Vector3d gyr(imu.ang_vel[0], imu.ang_vel[1], imu.ang_vel[2]);
        const Eigen::Vector3d acc(imu.lin_acc[0], imu.lin_acc[1], imu.lin_acc[2]);
        const Eigen::Vector3d w = gyr - x_.b_g;
        const Eigen::Vector3d a = acc - x_.b_a;
        const Eigen::Matrix3d R0 = x_.T_wb.linear();
        const Eigen::Matrix3d R1 = R0 * expSO3(w * dt);
        const Eigen::Vector3d a_w = 0.5 * (R0 + R1) * a - Eigen::Vector3d(0, 0, kGravity);
        const Eigen::Vector3d v1 = x_.v + a_w * dt;
        x_.T_wb.translation() += 0.5 * (x_.v + v1) * dt;
        x_.T_wb.linear() = R1;
        x_.v = v1;
        x_.P = propagateCov(dt, a, w, R1);
    }

    StateCov EkfLocalizer::propagateCov(double dt, const Eigen::Vector3d &a, const Eigen::Vector3d &w,
                                        const Eigen::Matrix3d &R) const
    {
        StateCov F = StateCov::Identity();
        const Eigen::Matrix3d Rw = rightJacobian(w * dt);
        F.block<3, 3>(0, 3) = -R * skew(a) * dt * dt;
        F.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity() * dt;
        F.block<3, 3>(3, 3) = Rw.transpose();
        F.block<3, 3>(3, 12) = -Rw.transpose() * dt;
        F.block<3, 3>(6, 3) = -R * skew(a) * dt;
        F.block<3, 3>(6, 9) = -R * dt;
        Eigen::Matrix<double, 15, 12> G = Eigen::Matrix<double, 15, 12>::Zero();
        G.block<3, 3>(0, 3) = R * dt * dt * 0.5;
        G.block<3, 3>(3, 0) = Rw.transpose() * dt;
        G.block<3, 3>(6, 3) = R * dt;
        G.block<3, 3>(9, 6) = Eigen::Matrix3d::Identity() * dt;
        G.block<3, 3>(12, 9) = Eigen::Matrix3d::Identity() * dt;
        Eigen::Matrix<double, 12, 12> Q = Eigen::Matrix<double, 12, 12>::Zero();
        for (int i = 0; i < 3; ++i)
        {
            Q(i, i) = cfg_.sigma_gyr * cfg_.sigma_gyr;
            Q(3 + i, 3 + i) = cfg_.sigma_acc * cfg_.sigma_acc;
            Q(6 + i, 6 + i) = cfg_.sigma_ba_rw * cfg_.sigma_ba_rw;
            Q(9 + i, 9 + i) = cfg_.sigma_bg_rw * cfg_.sigma_bg_rw;
        }
        return F * x_.P * F.transpose() + G * Q * G.transpose();
    }

    void EkfLocalizer::inject(const StateVec &dx)
    {
        x_.T_wb.translation() += dx.segment<3>(0);
        x_.T_wb.linear() = x_.T_wb.linear() * expSO3(dx.segment<3>(3));
        x_.v += dx.segment<3>(6);
        x_.b_a += dx.segment<3>(9);
        x_.b_g += dx.segment<3>(12);
    }

    TagUpdateResult EkfLocalizer::updateTags(const TagArrayObs &obs, const TagMap &map, const Eigen::Isometry3d &T_base_cam)
    {
        TagUpdateResult r{};
        if (!x_.initialized)
            reset();
        const double inflate = obs.clock_valid ? 1.0 : cfg_.clock_invalid_inflate;
        for (const auto &tag : obs.tags)
        {
            const TagPose *L = map.find(static_cast<int>(tag.tag_id));
            if (!L)
            {
                ++r.unknown_tag;
                continue;
            }
            // z：相机在 map 系的位姿 = L_m · inv(T_tag_cam)；再到 base：· inv(T_base_cam)
            const Eigen::Isometry3d T_cam = L->pose * tagPoseInCam(tag).inverse();
            const Eigen::Isometry3d z = T_cam * T_base_cam.inverse();
            // 残差（误差状态定义：T_wb_true = T_wb · exp(δθ)，δp 左加）
            const Eigen::Isometry3d E = x_.T_wb.inverse() * z;
            Eigen::Matrix<double, 6, 1> res;
            res.segment<3>(0) = E.translation();
            res.segment<3>(3) = logSO3(E.linear());
            // 观测协方差：配置噪声 × inflate（观测自带的 covariance 在 wire 里是位姿参数的，这里保守用配置）
            Eigen::Matrix<double, 6, 6> Rm = Eigen::Matrix<double, 6, 6>::Zero();
            for (int i = 0; i < 3; ++i)
            {
                Rm(i, i) = (cfg_.sigma_tag_pos * inflate) * (cfg_.sigma_tag_pos * inflate);
                Rm(3 + i, 3 + i) = (cfg_.sigma_tag_rot * inflate) * (cfg_.sigma_tag_rot * inflate);
            }
            Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
            H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
            H.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity();
            const Eigen::Matrix<double, 6, 6> S = H * x_.P * H.transpose() + Rm;
            const double d2 = (res.transpose() * S.inverse() * res)(0, 0);
            if (d2 > cfg_.mahalanobis_gate)
            {
                ++r.gated;
                continue;
            }
            const Eigen::Matrix<double, 15, 6> K = x_.P * H.transpose() * S.inverse();
            const StateVec dx = K * res;
            inject(dx);
            x_.P = (StateCov::Identity() - K * H) * x_.P;
            ++r.used;
        }
        return r;
    }

    void EkfLocalizer::updateOdom(const OdomSample &odom)
    {
        if (!x_.initialized)
            reset();
        // 速度观测（机体坐标系线速度 → map 系）
        const Eigen::Vector3d vb(odom.twist[0], odom.twist[1], odom.twist[2]);
        const Eigen::Vector3d z = x_.T_wb.linear() * vb;
        Eigen::Matrix<double, 3, 1> res = z - x_.v;
        Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
        H.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity();
        Eigen::Matrix3d Rm = Eigen::Matrix3d::Identity() * (cfg_.sigma_odom_vel * cfg_.sigma_odom_vel);
        const Eigen::Matrix3d S = H * x_.P * H.transpose() + Rm;
        const double d2 = (res.transpose() * S.inverse() * res)(0, 0);
        if (d2 > cfg_.mahalanobis_gate)
            return;
        const Eigen::Matrix<double, 15, 3> K = x_.P * H.transpose() * S.inverse();
        inject(K * res);
        x_.P = (StateCov::Identity() - K * H) * x_.P;
    }

    Eigen::Matrix<double, 6, 6> EkfLocalizer::poseCovariance() const
    {
        Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Zero();
        C.block<3, 3>(0, 0) = x_.P.block<3, 3>(0, 0);
        C.block<3, 3>(3, 3) = x_.P.block<3, 3>(3, 3);
        C.block<3, 3>(0, 3) = x_.P.block<3, 3>(0, 3);
        C.block<3, 3>(3, 0) = x_.P.block<3, 3>(3, 0);
        return C;
    }
} // namespace pv::slam
