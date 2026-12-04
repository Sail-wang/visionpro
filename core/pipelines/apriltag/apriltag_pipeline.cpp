#include "apriltag_pipeline.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace pv::core
{
    namespace
    {
        // OpenCV 光学系下的 tag 3D 角点：TL,TR,BR,BL（x 右、y 下、z=0）
        cv::Mat makeObjectPoints(double s)
        {
            const double h = s / 2.0;
        // 顺序与检测角点一致：TL, TR, BR, BL（图像 y 向下 = 相机系 y 向下），
        // 所以 TL 的物体坐标是 (-h, +h)；若按 y 向上排列，IPPE 会解出绕 x 轴 180° 的镜像姿态、t≈0
            return (cv::Mat_<double>(4, 3) << -h, h, 0, h, h, 0, h, -h, 0, -h, -h, 0);
        }
    } // namespace

    AprilTagPipeline::AprilTagPipeline() = default;
    AprilTagPipeline::~AprilTagPipeline() = default;

    Status AprilTagPipeline::configure(const PipelineSettings &s, PipelineContext &ctx)
    {
        ctx_ = ctx;
        const nlohmann::json &c = s.config;
        cfg_.family = c.value("family", "tag36h11");
        cfg_.tag_size_m = c.value("tag_size_m", 0.1651);
        cfg_.detector = c.value("detector", "apriltag3");
        cfg_.max_hamming = c.value("max_hamming", 0);
        cfg_.min_decision_margin = c.value("min_decision_margin", 30.0);
        cfg_.max_reprojection_px = c.value("max_reprojection_px", 2.0);
        cfg_.covariance_floor_px = c.value("covariance_floor_px", 0.5);
        cfg_.publish_empty = c.value("publish_empty", true);
        cfg_.quad_decimate = c.value("quad_decimate", 3);
        cfg_.nthreads = c.value("nthreads", 1);
        if (c.contains("tag_ids_allowlist") && c["tag_ids_allowlist"].is_array())
            for (const auto &v : c["tag_ids_allowlist"])
                cfg_.allowlist.push_back(v.get<int>());

        TagDetectorConfig dc;
        dc.family = cfg_.family;
        dc.max_hamming = cfg_.max_hamming;
        dc.min_decision_margin = cfg_.min_decision_margin;
        dc.quad_decimate = cfg_.quad_decimate;
        dc.nthreads = cfg_.nthreads;
        detector_ = makeTagDetector(cfg_.detector);
        Status st = detector_->open(dc);
        if (!st.ok())
            return st;

        // 内参：优先 ctx_.intrinsics（标定回填），否则按分辨率估一个（宽 = 焦距的 ~0.9 倍）
        K_ = cv::Mat::eye(3, 3, CV_64F);
        dist_ = cv::Mat::zeros(1, 4, CV_64F);
        if (ctx_.intrinsics && !ctx_.intrinsics->is_null())
        {
            const auto &j = *ctx_.intrinsics;
            K_.at<double>(0, 0) = j.value("fx", 0.0);
            K_.at<double>(1, 1) = j.value("fy", 0.0);
            K_.at<double>(0, 2) = j.value("cx", 0.0);
            K_.at<double>(1, 2) = j.value("cy", 0.0);
            // fx/fy 必须为正才算有效标定，否则走分辨率估算
            intrinsics_valid_ = K_.at<double>(0, 0) > 0.0 && K_.at<double>(1, 1) > 0.0;
            if (j.contains("dist") && j["dist"].is_array() && j["dist"].size() >= 4)
            {
                for (int i = 0; i < 4; ++i)
                    dist_.at<double>(0, i) = j["dist"][i].get<double>();
            }
        }
        object_points_ = makeObjectPoints(cfg_.tag_size_m);
        key_ = "pv/cameras/" + ctx.serial + "/tags";
        key_info_ = "pv/cameras/" + ctx.serial + "/info";
        return Status::Ok();
    }

    void AprilTagPipeline::toGray(const Frame &frame)
    {
        const auto &m = frame.meta();
        const cv::Mat raw(static_cast<int>(m.height), static_cast<int>(m.width), CV_8UC1,
                          const_cast<uint8_t *>(frame.data()), static_cast<size_t>(m.step));
        switch (frame.encoding())
        {
        case PixelEncoding::Mono8:
            raw.copyTo(gray_);
            break;
        case PixelEncoding::BayerRggb8:
            cv::cvtColor(raw, gray_, cv::COLOR_BayerRG2GRAY);
            break;
        case PixelEncoding::BayerBggr8:
            cv::cvtColor(raw, gray_, cv::COLOR_BayerBG2GRAY);
            break;
        case PixelEncoding::BayerGrbg8:
            cv::cvtColor(raw, gray_, cv::COLOR_BayerGR2GRAY);
            break;
        case PixelEncoding::BayerGbrg8:
            cv::cvtColor(raw, gray_, cv::COLOR_BayerGB2GRAY);
            break;
        case PixelEncoding::Bgr8:
        {
            const cv::Mat bgr(static_cast<int>(m.height), static_cast<int>(m.width), CV_8UC3,
                              const_cast<uint8_t *>(frame.data()), static_cast<size_t>(m.step));
            cv::cvtColor(bgr, gray_, cv::COLOR_BGR2GRAY);
            break;
        }
        case PixelEncoding::Rgb8:
        {
            const cv::Mat rgb(static_cast<int>(m.height), static_cast<int>(m.width), CV_8UC3,
                              const_cast<uint8_t *>(frame.data()), static_cast<size_t>(m.step));
            cv::cvtColor(rgb, gray_, cv::COLOR_RGB2GRAY);
            break;
        }
        default:
            gray_.release();
        }
        // 第一帧按实际分辨率补内参（没有标定时）。K_ 初值是单位阵（f=1），用它作"未设置"标记。
        if (!intrinsics_valid_ && !gray_.empty())
        {
            const double f = 0.9 * gray_.cols;
            K_.at<double>(0, 0) = f;
            K_.at<double>(1, 1) = f;
            K_.at<double>(0, 2) = gray_.cols / 2.0;
            K_.at<double>(1, 2) = gray_.rows / 2.0;
            intrinsics_valid_ = true;
        }
    }

    bool AprilTagPipeline::solvePose(const TagDetection &det, wire::TagObservation &out, const cv::Mat &K,
                                     const cv::Mat &dist)
    {
        const bool dbg = std::getenv("PV_TAG_DEBUG") != nullptr;
        // OpenCV 4.12 要求 objectPoints 与 imagePoints 同精度，全部用 double
        std::vector<cv::Point2d> img(4);
        for (int k = 0; k < 4; ++k)
            img[k] = cv::Point2d(det.corners[k * 2], det.corners[k * 2 + 1]);

        std::vector<cv::Point3d> obj;
        for (int i = 0; i < 4; ++i)
            obj.emplace_back(object_points_.at<double>(i, 0), object_points_.at<double>(i, 1), object_points_.at<double>(i, 2));

        // IPPE_SQUARE：平面方块的专用方法，返回两个解（err1 < err2），二义性用 err2/err1 判
        std::vector<cv::Vec3d> rvecs, tvecs;
        cv::Mat errs(2, 1, CV_64F); // reprojectionError 必须是 CV_32FC1/CV_64FC1 且预先定型
        try
        {
            cv::solvePnPGeneric(obj, img, K, dist, rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE, cv::noArray(),
                                cv::noArray(), errs);
        }
        catch (const cv::Exception &)
        {
            return false;
        }
        if (rvecs.empty())
        {
            if (dbg) std::fprintf(stderr, "[pose] reject: no solutions\n");
            return false;
        }
        // 平面二义性：IPPE 返回两个解（err1 ≤ err2）。若 err1/err2 > 0.2 说明第二解也几乎同样可信
        // → 真正的二义（两个不同的姿态都拟合），丢弃；否则解 1 明显更好，取解 1。
        // 正对标签时两解等价（平移相同），不视为二义。
        if (errs.rows >= 2)
        {
            const double e1 = errs.at<double>(0);
            const double e2 = errs.at<double>(1);
            if (e1 > 0 && e2 > 0 && e1 / e2 > 0.2 && rvecs.size() >= 2 && tvecs.size() >= 2)
            {
                const double dt = cv::norm(tvecs[0] - tvecs[1]);
                if (dt > 0.02) // 2 cm 以上差异 → 真二义，丢弃
                {
                    return false;
                }
            }
        }
        const cv::Vec3d rvec = rvecs[0];
        const cv::Vec3d tvec = tvecs[0];

        // 重投影 RMS（rvec/tvec 以 Mat 形式传入，避免 OutputArray 类型断言）
        // objectPoints 是 Point3d（double），OpenCV 4.12 要求 imagePoints 也是 double（Point2d）
        std::vector<cv::Point2d> proj;
        // Vec3d 直接转 Mat 是 1x1 的 3 通道矩阵，projectPoints 会把它当成 3 个点；必须 reshape 成 3x1 单通道
        const cv::Mat rmat(cv::Mat(rvec).reshape(1, 3)), tmat(cv::Mat(tvec).reshape(1, 3));
        cv::projectPoints(obj, rmat, tmat, K, dist, proj);
        double ss = 0;
        for (int k = 0; k < 4; ++k)
        {
            const double dx = proj[k].x - img[k].x, dy = proj[k].y - img[k].y;
            ss += dx * dx + dy * dy;
        }
        const double rms = std::sqrt(ss / 4.0);
        if (rms > cfg_.max_reprojection_px)
        {
            if (dbg) std::fprintf(stderr, "[pose] reject: rms=%.3f K=(%.1f,%.1f,%.1f,%.1f) t=(%.3f,%.3f,%.3f)\n", rms,
                                  K.at<double>(0, 0), K.at<double>(1, 1), K.at<double>(0, 2), K.at<double>(1, 2), tvec[0], tvec[1], tvec[2]);
            return false;
        }

        // 旋转 → 四元数（x,y,z,w）
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        // OpenCV 的 rvec 是 tag→camera；我们要的位姿是 tag 在相机系下：R, t 即是
        double qx, qy, qz, qw;
        {
            const double tr = R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2);
            if (tr > 0)
            {
                const double s = std::sqrt(tr + 1.0) * 2;
                qw = 0.25 * s;
                qx = (R.at<double>(2, 1) - R.at<double>(1, 2)) / s;
                qy = (R.at<double>(0, 2) - R.at<double>(2, 0)) / s;
                qz = (R.at<double>(1, 0) - R.at<double>(0, 1)) / s;
            }
            else if (R.at<double>(0, 0) > R.at<double>(1, 1) && R.at<double>(0, 0) > R.at<double>(2, 2))
            {
                const double s = std::sqrt(1.0 + R.at<double>(0, 0) - R.at<double>(1, 1) - R.at<double>(2, 2)) * 2;
                qw = (R.at<double>(2, 1) - R.at<double>(1, 2)) / s;
                qx = 0.25 * s;
                qy = (R.at<double>(0, 1) + R.at<double>(1, 0)) / s;
                qz = (R.at<double>(0, 2) + R.at<double>(2, 0)) / s;
            }
            else if (R.at<double>(1, 1) > R.at<double>(2, 2))
            {
                const double s = std::sqrt(1.0 + R.at<double>(1, 1) - R.at<double>(0, 0) - R.at<double>(2, 2)) * 2;
                qw = (R.at<double>(0, 2) - R.at<double>(2, 0)) / s;
                qx = (R.at<double>(0, 1) + R.at<double>(1, 0)) / s;
                qy = 0.25 * s;
                qz = (R.at<double>(1, 2) + R.at<double>(2, 1)) / s;
            }
            else
            {
                const double s = std::sqrt(1.0 + R.at<double>(2, 2) - R.at<double>(0, 0) - R.at<double>(1, 1)) * 2;
                qw = (R.at<double>(1, 0) - R.at<double>(0, 1)) / s;
                qx = (R.at<double>(0, 2) + R.at<double>(2, 0)) / s;
                qy = (R.at<double>(1, 2) + R.at<double>(2, 1)) / s;
                qz = 0.25 * s;
            }
        }

        out.tag_id = det.id;
        out.family = det.family;
        for (int k = 0; k < 8; ++k)
            out.corners[k] = det.corners[k];
        out.t[0] = static_cast<float>(tvec[0]);
        out.t[1] = static_cast<float>(tvec[1]);
        out.t[2] = static_cast<float>(tvec[2]);
        out.q[0] = static_cast<float>(qx);
        out.q[1] = static_cast<float>(qy);
        out.q[2] = static_cast<float>(qz);
        out.q[3] = static_cast<float>(qw);
        out.decision_margin = det.decision_margin;
        out.reprojection_px = static_cast<float>(rms);

        // 协方差：Σ ≈ σ_px² · (JᵀJ)⁻¹（6 参数：rvec 3 + tvec 3）
        const double sigma = std::max(rms, cfg_.covariance_floor_px);
        try
        {
            cv::Mat J;
            std::vector<cv::Point2d> tmp;
            cv::projectPoints(obj, rmat, tmat, K, dist, tmp, J);
            // J 是 (8 x 6)：按行是 [du/drx, du/dry, du/drz, du/dtx, du/dty, du/dtz; dv/...]
            cv::Mat JtJ = J.t() * J;
            cv::Mat cov = (JtJ.inv(cv::DECOMP_SVD)) * (sigma * sigma);
            // 6x6 行优先，顺序 rx,ry,rz,tx,ty,tz（与位姿参数顺序一致）
            for (int r = 0; r < 6; ++r)
                for (int c = 0; c < 6; ++c)
                    out.covariance[r * 6 + c] = static_cast<float>(cov.at<double>(r, c));
        }
        catch (const cv::Exception &)
        {
            for (auto &v : out.covariance)
                v = 0;
        }
        return true;
    }

    void AprilTagPipeline::onFrame(const Frame &frame)
    {
        const auto t0 = std::chrono::steady_clock::now();
        toGray(frame);
        if (gray_.empty())
            return;

        detector_->detect(gray_, detections_);

        observations_.clear();
        for (const auto &d : detections_)
        {
            if (!cfg_.allowlist.empty() &&
                std::find(cfg_.allowlist.begin(), cfg_.allowlist.end(), d.id) == cfg_.allowlist.end())
                continue;
            wire::TagObservation obs{};
            if (solvePose(d, obs, K_, dist_))
                observations_.push_back(obs);
        }
        if (observations_.empty() && !cfg_.publish_empty)
            return;

        wire::TagObservationArray hdr{};
        hdr.stamp_ns = static_cast<int64_t>(frame.meta().device_ts_ns);
        wire::setChar(hdr.serial, sizeof(hdr.serial), ctx_.serial);
        hdr.count = static_cast<uint32_t>(observations_.size());
        hdr.clock_valid = 1; // 由 CameraClock.valid 决定；管线拿不到相机实例，先按有效发布
        hdr.header.seq = seq_++;
        payload_ = wire::encodeTags(hdr, observations_.data());
        const bool ok = ctx_.publish && ctx_.publish(key_, payload_.data(), payload_.size(), PublishQos::DataDrop);

        const auto now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - t0).count();
        latency_ema_ = latency_ema_ == 0 ? ms : latency_ema_ * 0.9 + ms * 0.1;
        if (last_frame_time_.time_since_epoch().count() > 0)
        {
            const double dt = std::chrono::duration<double>(now - last_frame_time_).count();
            if (dt > 0)
                fps_ema_ = fps_ema_ == 0 ? 1.0 / dt : fps_ema_ * 0.9 + (1.0 / dt) * 0.1;
        }
        last_frame_time_ = now;
        std::lock_guard<std::mutex> lk(stats_mtx_);
        if (ok)
        {
            ++stats_.frames;
            stats_.bytes_out += payload_.size();
        }
        stats_.latency_ms = latency_ema_;
        stats_.fps = fps_ema_;
        stats_.backend = detector_ ? detector_->backendName() : "";
    }

    PipelineStats AprilTagPipeline::stats() const
    {
        std::lock_guard<std::mutex> lk(stats_mtx_);
        PipelineStats s = stats_;
        s.skipped = skipped_;
        return s;
    }

    void registerAprilTagPipeline()
    {
        PipelineRegistry::instance().add("apriltag", [] { return std::unique_ptr<IPipeline>(new AprilTagPipeline()); });
    }
} // namespace pv::core
