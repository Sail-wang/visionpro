#include "core/pipelines/calibration/calibration_pipeline.h"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_board.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>

#include "core/pipelines/preview/preview_pipeline.h"
#include "libs/wire/wire.h"

namespace pv::core
{
    namespace
    {
        cv::aruco::PredefinedDictionaryType dictFromName(const std::string &name, bool &ok)
        {
            ok = true;
            if (name == "DICT_4X4_50") return cv::aruco::DICT_4X4_50;
            if (name == "DICT_4X4_100") return cv::aruco::DICT_4X4_100;
            if (name == "DICT_5X5_50") return cv::aruco::DICT_5X5_50;
            if (name == "DICT_5X5_100") return cv::aruco::DICT_5X5_100;
            if (name == "DICT_6X6_50") return cv::aruco::DICT_6X6_50;
            if (name == "DICT_6X6_250") return cv::aruco::DICT_6X6_250;
            if (name == "DICT_7X7_1000") return cv::aruco::DICT_7X7_1000;
            ok = false;
            return cv::aruco::DICT_5X5_100;
        }

        // 俯仰 / 偏航 从 rvec 推：板法向 n = R·[0,0,1]；pitch = asin(n.y)，yaw = asin(n.x)
        void boardTilt(const cv::Vec3d &rvec, double &pitch_deg, double &yaw_deg)
        {
            cv::Mat R;
            cv::Rodrigues(cv::Mat(rvec).reshape(1, 3), R);
            const double nx = R.at<double>(0, 2), ny = R.at<double>(1, 2);
            pitch_deg = std::asin(std::clamp(ny, -1.0, 1.0)) * 180.0 / CV_PI;
            yaw_deg = std::asin(std::clamp(nx, -1.0, 1.0)) * 180.0 / CV_PI;
        }

        nlohmann::json statusJson(const CalibStatus &s)
        {
            nlohmann::json j;
            j["state"] = toString(s.state);
            j["frames"] = s.frames;
            j["min_frames"] = s.min_frames;
            j["max_frames"] = s.max_frames;
            j["pose_bins"] = s.pose_bins;
            j["pos_bins"] = s.pos_bins;
            if (s.state == CalibState::Done)
                j["rms_px"] = s.rms_px;
            if (!s.message.empty())
                j["message"] = s.message;
            if (!s.camera_info.is_null())
                j["camera_info"] = s.camera_info;
            return j;
        }
    } // namespace

    struct CalibrationPipeline::Impl
    {
        cv::aruco::Dictionary dict;
        cv::aruco::CharucoBoard board;
        cv::aruco::CharucoDetector detector;
        Impl(const cv::aruco::Dictionary &d, const cv::Size &sz, float sq, float mk)
            : dict(d), board(sz, sq, mk, d), detector(board)
        {
            cv::aruco::CharucoParameters cp;
            cp.minMarkers = 2;
            cp.tryRefineMarkers = true;
            detector.setCharucoParameters(cp);
            cv::aruco::DetectorParameters dp;
            dp.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
            dp.cornerRefinementWinSize = 3;
            detector.setDetectorParameters(dp);
        }
    };

    const char *toString(CalibState s)
    {
        switch (s)
        {
        case CalibState::Idle: return "idle";
        case CalibState::Warmup: return "warmup";
        case CalibState::Capturing: return "capturing";
        case CalibState::Solving: return "solving";
        case CalibState::Done: return "done";
        case CalibState::Failed: return "failed";
        }
        return "?";
    }

    CalibrationPipeline::CalibrationPipeline() = default;
    CalibrationPipeline::~CalibrationPipeline() = default;

    Status CalibrationPipeline::configure(const PipelineSettings &s, PipelineContext &ctx)
    {
        ctx_ = ctx;
        const auto &c = s.config;
        cfg_.squares_x = c.value("squares_x", cfg_.squares_x);
        cfg_.squares_y = c.value("squares_y", cfg_.squares_y);
        cfg_.square_len_m = c.value("square_len_m", cfg_.square_len_m);
        cfg_.marker_len_m = c.value("marker_len_m", cfg_.marker_len_m);
        cfg_.dictionary = c.value("dictionary", cfg_.dictionary);
        cfg_.min_samples = c.value("min_samples", cfg_.min_samples);
        cfg_.max_samples = c.value("max_samples", cfg_.max_samples);
        cfg_.warmup_frames = c.value("warmup_frames", cfg_.warmup_frames);
        cfg_.min_interval_ms = c.value("min_interval_ms", cfg_.min_interval_ms);
        cfg_.margin_px = c.value("margin_px", cfg_.margin_px);
        cfg_.pose_per_bin = c.value("pose_per_bin", cfg_.pose_per_bin);
        cfg_.pos_per_bin = c.value("pos_per_bin", cfg_.pos_per_bin);
        cfg_.max_rms_px = c.value("max_rms_px", cfg_.max_rms_px);
        cfg_.blur_min_var = c.value("blur_min_var", cfg_.blur_min_var);
        cfg_.stall_bins = c.value("stall_bins", cfg_.stall_bins);
        cfg_.stall_s = c.value("stall_s", cfg_.stall_s);
        if (cfg_.squares_x < 3 || cfg_.squares_y < 3)
            return makeError(1, "calibration: board too small");
        if (cfg_.marker_len_m >= cfg_.square_len_m)
            return makeError(1, "calibration: marker_len must be < square_len");

        bool ok = false;
        const auto dtype = dictFromName(cfg_.dictionary, ok);
        if (!ok)
            return makeError(1, "calibration: unknown dictionary " + cfg_.dictionary);
        const cv::aruco::Dictionary dict = cv::aruco::getPredefinedDictionary(dtype);
        impl_ = std::make_unique<Impl>(dict, cv::Size(cfg_.squares_x, cfg_.squares_y),
                                       static_cast<float>(cfg_.square_len_m), static_cast<float>(cfg_.marker_len_m));
        object_points_ = impl_->board.getChessboardCorners();
        pose_bin_count_.assign(static_cast<size_t>(cfg_.pose_bins_n) * cfg_.pose_bins_n, 0);
        pos_bin_count_.assign(static_cast<size_t>(cfg_.pos_bins_n) * cfg_.pos_bins_n, 0);
        key_ = "pv/cameras/" + ctx.serial + "/calib";
        return Status::Ok();
    }

    Status CalibrationPipeline::start()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (state_ == CalibState::Solving)
            return makeError(1, "calibration: solver busy");
        samples_.clear();
        std::fill(pose_bin_count_.begin(), pose_bin_count_.end(), 0);
        std::fill(pos_bin_count_.begin(), pos_bin_count_.end(), 0);
        rms_ = 0.0;
        camera_info_ = nlohmann::json();
        message_.clear();
        warmup_left_ = cfg_.warmup_frames;
        state_ = CalibState::Warmup;
        last_sample_time_ = std::chrono::steady_clock::time_point{};
        return Status::Ok();
    }

    void CalibrationPipeline::cancel()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        state_ = CalibState::Idle;
        message_.clear();
        samples_.clear();
        // 清 overlay
        if (auto p = std::static_pointer_cast<PreviewPipeline>(preview_))
            p->injectOverlay({}, 0, 0);
    }

    CalibStatus CalibrationPipeline::status() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        CalibStatus s;
        s.state = state_;
        s.frames = static_cast<int>(samples_.size());
        s.min_frames = cfg_.min_samples;
        s.max_frames = cfg_.max_samples;
        s.pose_bins = static_cast<int>(std::count_if(pose_bin_count_.begin(), pose_bin_count_.end(), [](int v) { return v > 0; }));
        s.pos_bins = static_cast<int>(std::count_if(pos_bin_count_.begin(), pos_bin_count_.end(), [](int v) { return v > 0; }));
        s.rms_px = rms_;
        s.message = message_;
        s.camera_info = camera_info_;
        return s;
    }

    void CalibrationPipeline::setPreview(const std::shared_ptr<IPipeline> &preview, int dst_w, int dst_h)
    {
        std::lock_guard<std::mutex> lk(mtx_);
        preview_ = preview;
        preview_w_ = dst_w;
        preview_h_ = dst_h;
    }

    void CalibrationPipeline::toGray(const Frame &frame)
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
    }

    bool CalibrationPipeline::detectBoard(std::vector<cv::Point2f> &corners, std::vector<int> &ids, cv::Vec3d &rvec,
                                          cv::Vec3d &tvec, bool &fully_visible)
    {
        corners.clear();
        ids.clear();
        impl_->detector.detectBoard(gray_, corners, ids);
        fully_visible = false;
        if (corners.size() < 6)
            return false;
        // 板完整在画面内：所有已检出的 charuco 角点距边界 > margin
        fully_visible = true;
        for (const auto &p : corners)
            if (p.x < cfg_.margin_px || p.y < cfg_.margin_px || p.x > gray_.cols - cfg_.margin_px ||
                p.y > gray_.rows - cfg_.margin_px)
            {
                fully_visible = false;
                break;
            }
        std::vector<cv::Point3f> obj;
        obj.reserve(ids.size());
        for (int id : ids)
            obj.push_back(object_points_[static_cast<size_t>(id)]);
        // 用估计内参做 solvePnP（分箱用；精度足够）
        const cv::Mat K = (cv::Mat_<double>(3, 3) << 0.9 * gray_.cols, 0, gray_.cols / 2.0, 0, 0.9 * gray_.cols,
                           gray_.rows / 2.0, 0, 0, 1);
        try
        {
            cv::solvePnP(obj, corners, K, cv::noArray(), rvec, tvec, false, cv::SOLVEPNP_IPPE);
        }
        catch (const cv::Exception &)
        {
            return false;
        }
        return true;
    }

    bool CalibrationPipeline::acceptSample(const std::vector<cv::Point2f> &corners, const cv::Vec3d &rvec,
                                           const cv::Vec3d &tvec, bool fully_visible, int &pose_bin, int &pos_bin)
    {
        (void)tvec;
        if (!fully_visible)
            return false;
        const auto now = std::chrono::steady_clock::now();
        if (last_sample_time_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double, std::milli>(now - last_sample_time_).count() < cfg_.min_interval_ms)
            return false;
        if (static_cast<int>(samples_.size()) >= cfg_.max_samples)
            return false;
        // 清晰度（可选）：Laplacian 标准差
        if (cfg_.blur_min_var > 0)
        {
            cv::Mat lap;
            cv::Laplacian(gray_, lap, CV_64F);
            cv::Scalar mean, sd;
            cv::meanStdDev(lap, mean, sd);
            if (sd[0] * sd[0] < cfg_.blur_min_var)
                return false;
        }
        // 姿态分箱：板法向 n = R·[0,0,1]，pitch = asin(n.y)，yaw = asin(n.x)，[-90, 90) 分 n 等份
        double pitch, yaw;
        boardTilt(rvec, pitch, yaw);
        const int n = cfg_.pose_bins_n;
        int py = std::clamp(static_cast<int>((pitch + 90.0) / 180.0 * n), 0, n - 1);
        int yw = std::clamp(static_cast<int>((yaw + 90.0) / 180.0 * n), 0, n - 1);
        pose_bin = py * n + yw;
        if (pose_bin_count_[static_cast<size_t>(pose_bin)] >= cfg_.pose_per_bin)
            return false;
        // 位置分箱：板中心所在画面网格
        cv::Point2f c(0, 0);
        for (const auto &p : corners) c += p;
        c *= 1.0f / static_cast<float>(corners.size());
        const int m = cfg_.pos_bins_n;
        int px = std::clamp(static_cast<int>(c.x / gray_.cols * m), 0, m - 1);
        int pxx = std::clamp(static_cast<int>(c.y / gray_.rows * m), 0, m - 1);
        pos_bin = pxx * m + px;
        if (pos_bin_count_[static_cast<size_t>(pos_bin)] >= cfg_.pos_per_bin)
            return false;
        return true;
    }

    void CalibrationPipeline::solve()
    {
        std::vector<std::vector<cv::Point2f>> img_pts;
        std::vector<std::vector<cv::Point3f>> obj_pts;
        img_pts.reserve(samples_.size());
        obj_pts.reserve(samples_.size());
        for (const auto &s : samples_)
        {
            img_pts.push_back(s.img);
            obj_pts.push_back(s.obj);
        }
        cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat dist(1, 5, CV_64F, cv::Scalar(0));
        cv::Mat rvecs, tvecs;
        double rms = 0;
        try
        {
            rms = cv::calibrateCamera(obj_pts, img_pts, gray_.size(), K, dist, rvecs, tvecs,
                                      cv::CALIB_FIX_K3, cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 50, 1e-9));
        }
        catch (const cv::Exception &e)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            state_ = CalibState::Failed;
            message_ = std::string("calibrateCamera: ") + e.what();
            return;
        }
        std::lock_guard<std::mutex> lk(mtx_);
        rms_ = rms;
        if (rms > cfg_.max_rms_px)
        {
            state_ = CalibState::Capturing;
            message_ = "rms too high (" + std::to_string(rms) + " px), keep capturing";
            return;
        }
        state_ = CalibState::Done;
        message_.clear();
        nlohmann::json ci;
        ci["serial"] = ctx_.serial;
        ci["width"] = gray_.cols;
        ci["height"] = gray_.rows;
        ci["model"] = model_;
        ci["fx"] = K.at<double>(0, 0);
        ci["fy"] = K.at<double>(1, 1);
        ci["cx"] = K.at<double>(0, 2);
        ci["cy"] = K.at<double>(1, 2);
        ci["dist"] = {dist.at<double>(0, 0), dist.at<double>(0, 1), dist.at<double>(0, 2), dist.at<double>(0, 3)};
        ci["rms_reprojection_px"] = rms;
        ci["samples"] = samples_.size();
        ci["solver"] = "opencv_pinhole_radtan";
        camera_info_ = ci;
        if (ctx_.publishJson)
            ctx_.publishJson(key_, ci);
        if (auto p = std::static_pointer_cast<PreviewPipeline>(preview_))
            p->injectOverlay({}, 0, 0);
    }

    void CalibrationPipeline::drawOverlay(const std::vector<cv::Point2f> &corners, const cv::Vec3d &rvec,
                                          const cv::Vec3d &tvec, bool accepted)
    {
        if (!preview_ || preview_w_ <= 0 || preview_h_ <= 0)
            return;
        // 缩放比：原图 → preview
        const double sx = static_cast<double>(preview_w_) / gray_.cols;
        const double sy = static_cast<double>(preview_h_) / gray_.rows;
        // 热区提示：3×3 位置箱，未填的画浅色边框，已满的画暗
        overlay_.assign(static_cast<size_t>(preview_w_) * preview_h_ * 4, 0);
        overlay_mat_ = cv::Mat(preview_h_, preview_w_, CV_8UC4, overlay_.data());
        for (int by = 0; by < cfg_.pos_bins_n; ++by)
        {
            for (int bx = 0; bx < cfg_.pos_bins_n; ++bx)
            {
                const int cnt = pos_bin_count_[static_cast<size_t>(by * cfg_.pos_bins_n + bx)];
                cv::Rect r(static_cast<int>(bx * preview_w_ / cfg_.pos_bins_n), static_cast<int>(by * preview_h_ / cfg_.pos_bins_n),
                           preview_w_ / cfg_.pos_bins_n, preview_h_ / cfg_.pos_bins_n);
                const cv::Scalar col = cnt >= cfg_.pos_per_bin ? cv::Scalar(60, 60, 60, 255) : cv::Scalar(80, 200, 80, 90);
                cv::rectangle(overlay_mat_, r, col, cnt >= cfg_.pos_per_bin ? -1 : 2);
            }
        }
        // 角点：绿 = 可收，红 = 不可收（不完整 / 分箱满 / 间隔不够）
        for (const auto &p : corners)
            cv::circle(overlay_mat_, cv::Point(static_cast<int>(p.x * sx), static_cast<int>(p.y * sy)), 3,
                       accepted ? cv::Scalar(0, 255, 0, 255) : cv::Scalar(0, 0, 255, 255), -1, cv::LINE_AA);
        // 板坐标轴
        const float L = static_cast<float>(cfg_.square_len_m * 2);
        std::vector<cv::Point3f> axes = {{0, 0, 0}, {L, 0, 0}, {0, L, 0}, {0, 0, -L}};
        std::vector<cv::Point2f> apts;
        const cv::Mat K = (cv::Mat_<double>(3, 3) << 0.9 * gray_.cols, 0, gray_.cols / 2.0, 0, 0.9 * gray_.cols,
                           gray_.rows / 2.0, 0, 0, 1);
        std::vector<cv::Point2d> aptsd;
        cv::projectPoints(axes, cv::Mat(rvec).reshape(1, 3), cv::Mat(tvec).reshape(1, 3), K, cv::noArray(), aptsd);
        std::vector<cv::Point> ip(4);
        for (int i = 0; i < 4; ++i)
            ip[i] = cv::Point(static_cast<int>(aptsd[i].x * sx), static_cast<int>(aptsd[i].y * sy));
        cv::line(overlay_mat_, ip[0], ip[1], cv::Scalar(0, 0, 255, 255), 2, cv::LINE_AA);
        cv::line(overlay_mat_, ip[0], ip[2], cv::Scalar(0, 255, 0, 255), 2, cv::LINE_AA);
        cv::line(overlay_mat_, ip[0], ip[3], cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
    }

    int CalibrationPipeline::poseBinsFilled() const
    {
        return static_cast<int>(std::count_if(pose_bin_count_.begin(), pose_bin_count_.end(), [](int v) { return v > 0; }));
    }

    void CalibrationPipeline::publishStatus()
    {
        if (!ctx_.publishJson)
            return;
        ctx_.publishJson(key_, statusJson(status()));
    }

    void CalibrationPipeline::onFrame(const Frame &frame)
    {
        const auto t0 = std::chrono::steady_clock::now();
        CalibState st;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            st = state_;
        }
        if (st == CalibState::Idle || st == CalibState::Done || st == CalibState::Failed)
            return;
        toGray(frame);
        if (gray_.empty())
            return;

        if (st == CalibState::Warmup)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (--warmup_left_ <= 0)
                state_ = CalibState::Capturing;
            return;
        }
        if (st == CalibState::Solving)
            return;

        // Capturing
        std::vector<cv::Point2f> corners;
        std::vector<int> ids;
        cv::Vec3d rvec, tvec;
        bool vis = false;
        const bool found = detectBoard(corners, ids, rvec, tvec, vis);
        int pose_bin = -1, pos_bin = -1;
        bool accepted = false;
        if (found)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (state_ == CalibState::Capturing)
                accepted = acceptSample(corners, rvec, tvec, vis, pose_bin, pos_bin);
            if (accepted)
            {
                Sample sm;
                sm.img = corners;
                sm.obj.reserve(ids.size());
                for (int id : ids)
                    sm.obj.push_back(object_points_[static_cast<size_t>(id)]);
                last_sample_time_ = std::chrono::steady_clock::now();
                ++pose_bin_count_[static_cast<size_t>(pose_bin)];
                ++pos_bin_count_[static_cast<size_t>(pos_bin)];
                samples_.push_back(std::move(sm));
            }
            last_corners_ = corners;
            last_ids_ = ids;
            last_rvec_ = rvec;
            last_tvec_ = tvec;
            last_visible_ = vis;
            last_accepted_ = accepted;
        }
        else
        {
            std::lock_guard<std::mutex> lk(mtx_);
            last_corners_.clear();
            last_ids_.clear();
            last_visible_ = false;
        }
        drawOverlay(found ? corners : last_corners_, found ? rvec : last_rvec_, found ? tvec : last_tvec_, accepted);
        publishStatus();
        if (accepted)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            const int n = static_cast<int>(samples_.size());
            // 覆盖度不再增长（分箱数 ≥ stall_bins 且 stall_s 内没有新样本）或达到上限 → 求解
            if (n >= cfg_.max_samples)
                state_ = CalibState::Solving;
            else if (n >= cfg_.min_samples && poseBinsFilled() + static_cast<int>(std::count_if(pos_bin_count_.begin(), pos_bin_count_.end(), [](int v) { return v > 0; })) >= cfg_.stall_bins)
            {
                if (last_accept_time_.time_since_epoch().count() == 0)
                    last_accept_time_ = std::chrono::steady_clock::now();
            }
        }
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if (state_ == CalibState::Capturing && last_accept_time_.time_since_epoch().count() > 0 &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - last_accept_time_).count() > cfg_.stall_s)
                state_ = CalibState::Solving;
        }
        if (state_ == CalibState::Solving)
            solve();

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
        ++stats_.frames;
        stats_.latency_ms = latency_ema_;
        stats_.fps = fps_ema_;
        stats_.backend = "opencv_charuco";
    }

    PipelineStats CalibrationPipeline::stats() const
    {
        std::lock_guard<std::mutex> lk(stats_mtx_);
        return stats_;
    }

    void registerCalibrationPipeline()
    {
        static bool once = false;
        if (once)
            return;
        once = true;
        PipelineRegistry::instance().add("calibration", [] {
            return std::unique_ptr<IPipeline>(new CalibrationPipeline());
        });
    }
} // namespace pv::core
