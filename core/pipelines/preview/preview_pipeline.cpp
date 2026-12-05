#include "preview_pipeline.h"

#include <algorithm>
#include <cstring>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "libs/video/video_encoder.h"
#include "libs/wire/wire.h"

namespace pv::core
{
    namespace
    {
        constexpr int kMaxWidth = 1280;
        constexpr int kMaxHeight = 720;
        constexpr int kKeyframeInterval = 30;
        constexpr auto kUnloadDebounce = std::chrono::seconds(1);

        void fitSize(int src_w, int src_h, int max_w, int max_h, int &dst_w, int &dst_h)
        {
            const double scale = std::min(static_cast<double>(max_w) / src_w, static_cast<double>(max_h) / src_h);
            dst_w = std::max(2, static_cast<int>(src_w * scale) & ~1);
            dst_h = std::max(2, static_cast<int>(src_h * scale) & ~1);
        }
    } // namespace

    PreviewPipeline::PreviewPipeline() = default;
    PreviewPipeline::~PreviewPipeline() = default;

    Status PreviewPipeline::configure(const PipelineSettings &s, PipelineContext &ctx)
    {
        ctx_ = ctx;
        const nlohmann::json &c = s.config;
        cfg_.max_width = c.value("max_width", 1280);
        cfg_.fps = c.value("fps", 30);
        cfg_.bitrate_kbps = c.value("bitrate_kbps", 4000);
        cfg_.gop = c.value("gop", 30);
        cfg_.nv12 = c.value("nv12", true);
        cfg_.quality = c.value("quality", 80);
        cfg_.encoding = c.value("encoding", "mjpeg");
        if (cfg_.encoding == "jpg")
            cfg_.encoding = "mjpeg";
        if (cfg_.encoding != "mjpeg" && cfg_.encoding != "h264")
            return Status::error(1, "unknown preview encoding: " + cfg_.encoding + " (mjpeg|h264)");
        mjpeg_ = cfg_.encoding == "mjpeg";
        if (!mjpeg_ && c.contains("encoder") && c["encoder"].is_array())
            for (const auto &e : c["encoder"])
                cfg_.encoders.push_back(e.get<std::string>());
        if (!mjpeg_ && cfg_.encoders.empty())
            cfg_.encoders = video::defaultEncoderPreference();

        key_ = "pv/cameras/" + ctx.serial + "/preview";
        key_info_ = "pv/cameras/" + ctx.serial + "/preview_info";

        // 目标尺寸在第一帧按实际宽高算（相机可能换分辨率）；编码器延迟到第一帧再开
        dst_w_ = dst_h_ = 0;
        needs_keyframe_ = true;
        return Status::Ok();
    }

    void PreviewPipeline::checkLazyUnload()
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_check_ < std::chrono::milliseconds(500))
            return;
        last_check_ = now;
        int subs = ctx_.subscriberCount ? ctx_.subscriberCount(key_) : -1;
        if (subs < 0)
            subs = 1; // 不支持跟踪：视为始终有订阅者（由 server 控制消息回退）
        if (subs == 0)
        {
            if (!no_subscriber_)
            {
                no_subscriber_ = true;
                no_subscriber_since_ = now;
            }
            else if (now - no_subscriber_since_ >= kUnloadDebounce)
            {
                want_unload_.store(true);
            }
        }
        else
        {
            no_subscriber_ = false;
        }
    }

    void PreviewPipeline::onFrame(const Frame &frame)
    {
        checkLazyUnload();
        if (want_unload_.load())
            return;

        // 入口限速：相机 120 fps → preview 30/60 fps
        const int src_fps_est = 120; // 粗略：由 fps 配置与相机帧率共同决定；这里按每 N 帧丢 1
        fps_div_ = std::max(1, src_fps_est / std::max(1, cfg_.fps));
        if (++fps_mod_ % fps_div_ != 0)
            return;

        const auto t0 = std::chrono::steady_clock::now();
        const auto &m = frame.meta();
        if (dst_w_ == 0)
        {
            fitSize(static_cast<int>(m.width), static_cast<int>(m.height), std::min(cfg_.max_width, kMaxWidth), kMaxHeight,
                    dst_w_, dst_h_);
            if (!mjpeg_)
            {
                video::EncoderConfig ec;
                ec.width = dst_w_;
                ec.height = dst_h_;
                ec.fps = cfg_.fps;
                ec.bitrate_kbps = cfg_.bitrate_kbps;
                ec.gop = cfg_.gop;
                ec.pixel_format = cfg_.nv12 ? "nv12" : "yuv420p";
                std::vector<std::pair<std::string, std::string>> tried;
                encoder_ = video::makeEncoder(&tried);
                Status st = encoder_->open(ec, cfg_.encoders);
                if (!st.ok())
                {
                    encoder_.reset();
                    {
                        std::lock_guard<std::mutex> lk(stats_mtx_);
                        ++stats_.errors;
                    }
                    if (ctx_.log)
                        ctx_.log("error", "preview: no encoder available");
                    return;
                }
            }
            if (ctx_.log)
                ctx_.log("info", "preview: " + cfg_.encoding + " " + (mjpeg_ ? std::string("jpeg") : encoder_->backendName()) +
                                     " " + std::to_string(dst_w_) + "x" + std::to_string(dst_h_));
            // 预览参数镜像给前端（WebCodecs 配置 / mode）
            if (ctx_.publishJson)
                ctx_.publishJson(key_info_, {{"sn", ctx_.serial},
                                             {"width", dst_w_},
                                             {"height", dst_h_},
                                             {"fps", cfg_.fps},
                                             {"mode", cfg_.encoding},
                                             {"codec", mjpeg_ ? "mjpeg" : "avc1.640028"},
                                             {"encoder", mjpeg_ ? "jpeg" : encoder_->backendName()}});
        }

        const bool keyframe = mjpeg_ || needs_keyframe_ || (frame_pts_ % cfg_.gop == 0);
        if (encodeAndPublish(frame, keyframe))
        {
            needs_keyframe_ = false;
            ++frame_pts_;
            ++frame_count_;
        }
        const auto now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - t0).count();
        latency_ema_ = latency_ema_ == 0 ? ms : latency_ema_ * 0.9 + ms * 0.1;
        if (last_frame_time_.time_since_epoch().count() > 0)
        {
            const double dt = std::chrono::duration<double>(now - last_frame_time_).count();
            if (dt > 0)
            {
                const double inst = 1.0 / dt;
                fps_ema_ = fps_ema_ == 0 ? inst : fps_ema_ * 0.9 + inst * 0.1;
            }
        }
        last_frame_time_ = now;
        std::lock_guard<std::mutex> lk(stats_mtx_);
        stats_.fps = fps_ema_;
        stats_.latency_ms = latency_ema_;
    }

    bool PreviewPipeline::encodeAndPublish(const Frame &frame, bool keyframe)
    {
        if (mjpeg_)
            return encodeJpegAndPublish(frame);
        if (!encoder_)
            return false;
        // 像素格式转换（管线线程内）
        if (!video::convertToYuv(frame, dst_w_, dst_h_, cfg_.nv12, yuv_).ok())
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.errors;
            return false;
        }
        // 叠加层合成（标定期间）
        {
            std::lock_guard<std::mutex> lk(overlay_mtx_);
            if (!overlay_bgra_.empty() && overlay_w_ == dst_w_ && overlay_h_ == dst_h_)
            {
                // 简单 alpha 混合到 Y 平面（叠加层 A>128 才画；灰度近似）
                uint8_t *y = yuv_.data();
                for (int yy = 0; yy < dst_h_; ++yy)
                    for (int xx = 0; xx < dst_w_; ++xx)
                    {
                        const uint8_t *px = &overlay_bgra_[(static_cast<size_t>(yy) * dst_w_ + xx) * 4];
                        if (px[3] > 128)
                        {
                            const int lum = (px[2] * 299 + px[1] * 587 + px[0] * 114) / 1000;
                            y[static_cast<size_t>(yy) * dst_w_ + xx] = static_cast<uint8_t>(lum);
                        }
                    }
            }
        }

        if (!encoder_->encode(yuv_.data(), yuv_.size(), keyframe, nalus_).ok() || nalus_.empty())
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.errors;
            return false;
        }

        // H264Segment：header + nal_sizes + data；每帧一段
        wire::H264Segment seg{};
        seg.stamp_ns = static_cast<int64_t>(frame.meta().device_ts_ns);
        wire::setChar(seg.serial, sizeof(seg.serial), ctx_.serial);
        seg.width = static_cast<uint16_t>(dst_w_);
        seg.height = static_cast<uint16_t>(dst_h_);
        seg.fps = static_cast<uint16_t>(cfg_.fps);
        if (keyframe)
            seg.header.flags |= wire::kFlagKeyframe;
        seg.header.seq = seq_++;
        segment_ = wire::encodeH264(seg, nalus_);
        const bool ok = ctx_.publish && ctx_.publish(key_, segment_.data(), segment_.size(), PublishQos::RealTimeDrop);
        if (ok)
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.frames;
            stats_.bytes_out += segment_.size();
            stats_.backend = encoder_->backendName();
        }
        return ok;
    }

    void PreviewPipeline::flush()
    {
        if (encoder_)
            encoder_->flush(nalus_);
        encoder_.reset();
    }

    bool PreviewPipeline::encodeJpegAndPublish(const Frame &frame)
    {
        if (!video::convertToBgr(frame, dst_w_, dst_h_, bgr_).ok())
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.errors;
            return false;
        }
        compositeOverlayBgr(bgr_.data());

        const cv::Mat img(dst_h_, dst_w_, CV_8UC3, bgr_.data());
        jpeg_.clear();
        if (!cv::imencode(".jpg", img, jpeg_, {cv::IMWRITE_JPEG_QUALITY, cfg_.quality}) || jpeg_.empty())
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.errors;
            return false;
        }

        wire::JpegFrame jf{};
        jf.stamp_ns = static_cast<int64_t>(frame.meta().device_ts_ns);
        jf.width = static_cast<uint16_t>(dst_w_);
        jf.height = static_cast<uint16_t>(dst_h_);
        jf.header.seq = seq_++;
        segment_ = wire::encodeJpeg(jf, jpeg_.data(), jpeg_.size());
        const bool ok = ctx_.publish && ctx_.publish(key_, segment_.data(), segment_.size(), PublishQos::RealTimeDrop);
        if (ok)
        {
            std::lock_guard<std::mutex> lk(stats_mtx_);
            ++stats_.frames;
            stats_.bytes_out += segment_.size();
            stats_.backend = "jpeg";
        }
        return ok;
    }

    void PreviewPipeline::compositeOverlayBgr(uint8_t *bgr)
    {
        std::lock_guard<std::mutex> lk(overlay_mtx_);
        if (overlay_bgra_.empty() || overlay_w_ != dst_w_ || overlay_h_ != dst_h_)
            return;
        for (int y = 0; y < dst_h_; ++y)
            for (int x = 0; x < dst_w_; ++x)
            {
                const uint8_t *px = &overlay_bgra_[(static_cast<size_t>(y) * dst_w_ + x) * 4];
                if (px[3] <= 128)
                    continue;
                uint8_t *d = bgr + (static_cast<size_t>(y) * dst_w_ + x) * 3;
                d[0] = px[0];
                d[1] = px[1];
                d[2] = px[2];
            }
    }

    PipelineStats PreviewPipeline::stats() const
    {
        std::lock_guard<std::mutex> lk(stats_mtx_);
        PipelineStats s = stats_;
        s.skipped = skipped_;
        return s;
    }

    void PreviewPipeline::injectOverlay(const std::vector<uint8_t> &bgra, int w, int h)
    {
        std::lock_guard<std::mutex> lk(overlay_mtx_);
        overlay_bgra_ = bgra;
        overlay_w_ = w;
        overlay_h_ = h;
    }

    // 注册
    void registerPreviewPipeline()
    {
        PipelineRegistry::instance().add("preview", [] { return std::unique_ptr<IPipeline>(new PreviewPipeline()); });
    }
} // namespace pv::core
