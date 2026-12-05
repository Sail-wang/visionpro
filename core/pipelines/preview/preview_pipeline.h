#pragma once
#ifndef PV_PREVIEW_PIPELINE_H
#define PV_PREVIEW_PIPELINE_H

// ============================================================
// Preview 管线：缩放到 ≤720p（保长宽比）→ 编码 → Zenoh。
//   * encoding: mjpeg（默认，每帧独立 JPEG，丢帧不会花屏/鬼影）
//               h264 （硬编，带宽低，但依赖参考链，供测试对比）
//
// 懒加载：订阅者数 0 持续 1 s → want_unload（Runner 卸载，释放编码器与 hub 槽）。
// 标定管线可 InjectOverlay：下一帧编码前把叠加层合成上去（alpha 混合，只在 preview 分辨率）。
// 热路径：configure 时算好目标尺寸 / topic key / 编码器；onFrame 零堆分配（复用缓冲）。
// ============================================================

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

#include "core/pipeline/pipeline.h"

namespace pv::video
{
    class IVideoEncoder;
}

namespace pv::core
{
    // 显式注册（避免静态库被链接器按"未被引用"整段裁掉）
    void registerPreviewPipeline();

    class PreviewPipeline final : public IPipeline
    {
    public:
        PreviewPipeline();
        ~PreviewPipeline() override;

        Status configure(const PipelineSettings &s, PipelineContext &ctx) override;
        void onFrame(const Frame &frame) override;
        void flush() override;
        PipelineStats stats() const override;

        // 标定管线调用：注入叠加层（BGRA，尺寸 = preview 目标尺寸；空 = 清除）
        void injectOverlay(const std::vector<uint8_t> &bgra, int w, int h);
        // 标定管线需要知道叠加层的目标尺寸（configure 后有效；未配置返回 0×0）
        void dstSize(int &w, int &h) const
        {
            w = dst_w_;
            h = dst_h_;
        }

    private:
        void checkLazyUnload();
        bool encodeAndPublish(const Frame &frame, bool keyframe);
        bool encodeJpegAndPublish(const Frame &frame);
        void compositeOverlayBgr(uint8_t *bgr);

        PipelineContext ctx_;
        struct Config
        {
            int max_width = 1280;
            int fps = 30;
            int bitrate_kbps = 4000;
            int gop = 30;
            bool nv12 = true;
            std::string encoding = "mjpeg"; // "mjpeg" | "h264"
            int quality = 80;               // JPEG 质量
            std::vector<std::string> encoders;
        } cfg_;
        int dst_w_ = 0, dst_h_ = 0;
        std::string key_;
        std::string key_info_;
        bool mjpeg_ = true;
        std::unique_ptr<video::IVideoEncoder> encoder_;
        std::vector<uint8_t> yuv_;
        std::vector<uint8_t> bgr_;
        std::vector<uint8_t> jpeg_;
        std::vector<std::vector<uint8_t>> nalus_;
        std::vector<uint8_t> segment_;
        uint64_t seq_ = 0;
        int64_t frame_pts_ = 0;
        uint64_t frame_count_ = 0;
        int fps_div_ = 1;   // 入口限速：每 N 帧处理 1 帧
        int fps_mod_ = 0;
        bool needs_keyframe_ = true;

        // 懒加载
        std::chrono::steady_clock::time_point last_check_{};
        std::chrono::steady_clock::time_point no_subscriber_since_{};
        bool no_subscriber_ = false;
        std::atomic<bool> want_unload_{false};

        // overlay（标定注入；加锁，低频）
        std::mutex overlay_mtx_;
        std::vector<uint8_t> overlay_bgra_;
        int overlay_w_ = 0, overlay_h_ = 0;

        mutable std::mutex stats_mtx_;
        PipelineStats stats_;
        double latency_ema_ = 0;
        double fps_ema_ = 0;
        std::chrono::steady_clock::time_point last_frame_time_{};
        uint64_t skipped_ = 0;
    };
} // namespace pv::core

#endif // PV_PREVIEW_PIPELINE_H
