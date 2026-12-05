#pragma once
#ifndef PV_VIDEO_ENCODER_H
#define PV_VIDEO_ENCODER_H

// ============================================================
// 视频编码抽象：ffmpeg/libavcodec 封装（qsv / mf / rkmpp / x264 按优先级回退）。
// 只有 libs/video 引用 libavcodec；上层只看到 IVideoEncoder。
//
// 输出：Annex-B NAL 列表（每个 NAL 含起始码 00 00 00 01），供 H264Segment 封装。
// 延迟：low-latency（bframes=0、lookahead=0、zerolatency），GOP 固定。
// ============================================================

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "core/common/status.h"
#include "libs/protocol/protocol.h"

namespace pv::video
{
    struct EncoderConfig
    {
        int width = 1280;
        int height = 720;
        int fps = 30;
        int bitrate_kbps = 4000;
        int gop = 30;   // 关键帧间隔（帧）
        bool low_latency = true;
        std::string pixel_format; // "nv12" | "yuv420p"（硬编多为 nv12）
    };

    struct EncoderStats
    {
        uint64_t frames = 0;
        uint64_t bytes = 0;
        uint64_t keyframes = 0;
        double encode_ms_ema = 0;
    };

    class IVideoEncoder
    {
    public:
        virtual ~IVideoEncoder() = default;

        // 打开编码会话：按 preferred 顺序尝试，成功后 backendName() 有效
        virtual Status open(const EncoderConfig &cfg, const std::vector<std::string> &preferred) = 0;
        // 输入 I420 / NV12（取决于 cfg.pixel_format），输出完整 NAL（Annex-B）。
        // force_keyframe=true 请求 IDR。返回的 nalus 在下次 encode 前有效（内部复用）。
        virtual Status encode(const uint8_t *frame, size_t size, bool force_keyframe,
                              std::vector<std::vector<uint8_t>> &nalus_out) = 0;
        // 冲刷编码器内部缓存（结束时调用）
        virtual void flush(std::vector<std::vector<uint8_t>> &nalus_out) = 0;
        virtual void close() = 0;
        virtual std::string backendName() const = 0;
        virtual bool isOpen() const = 0;
        virtual EncoderStats stats() const = 0;
    };

    // 创建 ffmpeg 编码器；open() 时按 preferred 顺序尝试，全部失败返回错误并记录每个后端原因。
    std::unique_ptr<IVideoEncoder> makeEncoder(std::vector<std::pair<std::string, std::string>> *tried = nullptr);

    // 默认优先级：x86 → qsv, mf, x264；ARM → rkmpp, x264
    std::vector<std::string> defaultEncoderPreference();

    // 像素格式转换：pv::Frame（Mono8 / Bayer / BGR）→ NV12 或 I420，可同时缩放。
    // 目标宽高必须为偶数。输出缓冲由调用方提供（大小 = w*h*3/2）。
    Status convertToYuv(const Frame &frame, int dst_w, int dst_h, bool nv12, std::vector<uint8_t> &out);

    // 转成紧密排列的 BGR24（MJPEG 预览用）。输出缓冲大小 = w*h*3，行距 = w*3。
    Status convertToBgr(const Frame &frame, int dst_w, int dst_h, std::vector<uint8_t> &out);

    // 工具：列出当前 ffmpeg 构建里可用的 H.264 编码器名（诊断 / 配置校验）
    std::vector<std::string> availableH264Encoders();
} // namespace pv::video

#endif // PV_VIDEO_ENCODER_H
