#include "video_encoder.h"

#include <algorithm>
#include <chrono>
#include <cstring>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

namespace pv::video
{
    namespace
    {
        AVPixelFormat toAvFormat(PixelEncoding e)
        {
            switch (e)
            {
            case PixelEncoding::Mono8: return AV_PIX_FMT_GRAY8;
            case PixelEncoding::Rgb8: return AV_PIX_FMT_RGB24;
            case PixelEncoding::Bgr8: return AV_PIX_FMT_BGR24;
            case PixelEncoding::BayerRggb8: return AV_PIX_FMT_BAYER_RGGB8;
            case PixelEncoding::BayerBggr8: return AV_PIX_FMT_BAYER_BGGR8;
            case PixelEncoding::BayerGrbg8: return AV_PIX_FMT_BAYER_GRBG8;
            case PixelEncoding::BayerGbrg8: return AV_PIX_FMT_BAYER_GBRG8;
            default: return AV_PIX_FMT_NONE;
            }
        }

        // 按 Annex-B 起始码切分成 NAL（去掉起始码）
        void splitAnnexB(const uint8_t *data, int size, std::vector<std::vector<uint8_t>> &out)
        {
            out.clear();
            if (!data || size <= 0)
                return;
            int i = 0;
            // 找第一个起始码
            auto startCodeLen = [&](int p) -> int {
                if (p + 3 <= size && data[p] == 0 && data[p + 1] == 0 && data[p + 2] == 1)
                    return 3;
                if (p + 4 <= size && data[p] == 0 && data[p + 1] == 0 && data[p + 2] == 0 && data[p + 3] == 1)
                    return 4;
                return 0;
            };
            while (i < size)
            {
                const int sc = startCodeLen(i);
                if (!sc)
                {
                    ++i;
                    continue;
                }
                const int nal_start = i + sc;
                int j = nal_start;
                int next = size;
                while (j + 3 <= size)
                {
                    if (startCodeLen(j))
                    {
                        next = j;
                        break;
                    }
                    ++j;
                }
                out.emplace_back(data + nal_start, data + next);
                i = next;
            }
        }

        class FfmpegEncoder final : public IVideoEncoder
        {
        public:
        ~FfmpegEncoder() override { close(); }

        Status open(const EncoderConfig &cfg, const std::vector<std::string> &preferred) override
        {
            close();
            cfg_ = cfg;
            preferred_ = preferred;
            const AVCodec *codec = nullptr;
            for (const auto &name : preferred_)
            {
                codec = avcodec_find_encoder_by_name(name.c_str());
                if (codec)
                {
                    backend_ = name;
                    break;
                }
                if (tried_)
                    tried_->emplace_back(name, "encoder not found in this ffmpeg build");
            }
            if (!codec)
                return Status::error(1, "no encoder available");

            ctx_ = avcodec_alloc_context3(codec);
            if (!ctx_)
                return Status::error(1, "avcodec_alloc_context3 failed");
            ctx_->width = cfg.width;
            ctx_->height = cfg.height;
            ctx_->time_base = {1, cfg.fps};
            ctx_->framerate = {cfg.fps, 1};
            ctx_->bit_rate = static_cast<int64_t>(cfg.bitrate_kbps) * 1000;
            ctx_->gop_size = cfg.gop;
            ctx_->max_b_frames = 0;
            ctx_->pix_fmt = cfg.pixel_format == "yuv420p" ? AV_PIX_FMT_YUV420P : AV_PIX_FMT_NV12;
            ctx_->thread_count = 1; // 管线并行度由"每管线一线程"提供
            ctx_->flags |= AV_CODEC_FLAG_LOW_DELAY;
            if (cfg.low_latency)
            {
                if (backend_ == "libx264")
                {
                    av_opt_set(ctx_->priv_data, "preset", "ultrafast", 0);
                    av_opt_set(ctx_->priv_data, "tune", "zerolatency", 0);
                }
                else
                {
                    // QSV / MF / NVENC：preset 名称不同，低延迟靠 look_ahead=0 / async_depth=1
                    av_opt_set(ctx_->priv_data, "preset", "veryfast", 0);
                    av_opt_set_int(ctx_->priv_data, "look_ahead", 0, 0);
                    av_opt_set_int(ctx_->priv_data, "async_depth", 1, 0);
                    // 必须显式要求 IDR：否则 QSV 的关键帧请求可能产出非 IDR 切片（nal type 1），
                    // WebCodecs 拒绝把它当 key 帧，解码器永远起不来
                    av_opt_set_int(ctx_->priv_data, "forced_idr", 1, 0);
                    av_opt_set_int(ctx_->priv_data, "idr_interval", 1, 0);
                }
            }

            frame_ = av_frame_alloc();
            frame_->format = ctx_->pix_fmt;
            frame_->width = cfg.width;
            frame_->height = cfg.height;
            if (av_frame_get_buffer(frame_, 32) < 0)
            {
                close();
                return Status::error(1, "av_frame_get_buffer failed");
            }
            pkt_ = av_packet_alloc();

            int ret = avcodec_open2(ctx_, codec, nullptr);
            if (ret < 0)
            {
                char buf[256] = {};
                av_strerror(ret, buf, sizeof(buf));
                if (tried_)
                    tried_->emplace_back(backend_, std::string("avcodec_open2: ") + buf);
                close();
                return Status::error(ret, backend_ + ": avcodec_open2 failed: " + buf);
            }
            return Status::Ok();
        }

        Status encode(const uint8_t *frame, size_t size, bool force_keyframe,
                      std::vector<std::vector<uint8_t>> &nalus_out) override
        {
            if (!ctx_ || !frame_)
                return Status::error(1, "not open");
            const size_t need = static_cast<size_t>(ctx_->width) * ctx_->height * 3 / 2;
            if (size < need)
                return Status::error(1, "frame too small");

            av_frame_make_writable(frame_);
            if (ctx_->pix_fmt == AV_PIX_FMT_NV12)
            {
                // 连续 I420/NV12 输入：直接拷贝到 AVFrame 的 plane（按行对齐拷贝）
                copyPlane(frame, ctx_->width, frame_->data[0], frame_->linesize[0], ctx_->width, ctx_->height);
                copyPlane(frame + ctx_->width * ctx_->height, ctx_->width, frame_->data[1], frame_->linesize[1],
                          ctx_->width, ctx_->height / 2);
            }
            else
            {
                copyPlane(frame, ctx_->width, frame_->data[0], frame_->linesize[0], ctx_->width, ctx_->height);
                const uint8_t *u = frame + ctx_->width * ctx_->height;
                const uint8_t *v = u + (ctx_->width / 2) * (ctx_->height / 2);
                copyPlane(u, ctx_->width / 2, frame_->data[1], frame_->linesize[1], ctx_->width / 2, ctx_->height / 2);
                copyPlane(v, ctx_->width / 2, frame_->data[2], frame_->linesize[2], ctx_->width / 2, ctx_->height / 2);
            }
            frame_->pts = pts_++;
            frame_->pict_type = force_keyframe ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;

            const auto t0 = std::chrono::steady_clock::now();
            int ret = avcodec_send_frame(ctx_, frame_);
            if (ret < 0)
                return Status::error(ret, "avcodec_send_frame failed");
            nalus_out.clear();
            while (ret >= 0)
            {
                ret = avcodec_receive_packet(ctx_, pkt_);
                if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF)
                    break;
                if (ret < 0)
                    return Status::error(ret, "avcodec_receive_packet failed");
                std::vector<std::vector<uint8_t>> part;
                splitAnnexB(pkt_->data, pkt_->size, part);
                if (pkt_->flags & AV_PKT_FLAG_KEY)
                {
                    ++keyframes_;
                }
                for (auto &n : part)
                {
                    bytes_ += n.size();
                    nalus_out.push_back(std::move(n));
                }
                av_packet_unref(pkt_);
            }
            ++frames_;
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            encode_ms_ema = encode_ms_ema == 0 ? ms : encode_ms_ema * 0.9 + ms * 0.1;
            return Status::Ok();
        }

        void flush(std::vector<std::vector<uint8_t>> &nalus_out) override
        {
            if (!ctx_)
                return;
            avcodec_send_frame(ctx_, nullptr);
            nalus_out.clear();
            while (true)
            {
                const int ret = avcodec_receive_packet(ctx_, pkt_);
                if (ret < 0)
                    break;
                std::vector<std::vector<uint8_t>> part;
                splitAnnexB(pkt_->data, pkt_->size, part);
                for (auto &n : part)
                    nalus_out.push_back(std::move(n));
                av_packet_unref(pkt_);
            }
        }

        void close() override
        {
            if (ctx_)
                avcodec_free_context(&ctx_);
            if (frame_)
                av_frame_free(&frame_);
            if (pkt_)
                av_packet_free(&pkt_);
        }

        std::string backendName() const override { return backend_; }
        bool isOpen() const override { return ctx_ != nullptr; }
        EncoderStats stats() const override { return {frames_, bytes_, keyframes_, encode_ms_ema}; }

        void setTried(std::vector<std::pair<std::string, std::string>> *t) { tried_ = t; }

    private:
        static void copyPlane(const uint8_t *src, int src_stride, uint8_t *dst, int dst_stride, int w, int h)
        {
            for (int y = 0; y < h; ++y)
                std::memcpy(dst + static_cast<ptrdiff_t>(y) * dst_stride, src + static_cast<ptrdiff_t>(y) * src_stride,
                            static_cast<size_t>(w));
        }

        EncoderConfig cfg_;
        AVCodecContext *ctx_ = nullptr;
        AVFrame *frame_ = nullptr;
        AVPacket *pkt_ = nullptr;
        std::string backend_;
        std::vector<std::string> preferred_;
        std::vector<std::pair<std::string, std::string>> *tried_ = nullptr;
        int64_t pts_ = 0;
        uint64_t frames_ = 0, bytes_ = 0, keyframes_ = 0;
        double encode_ms_ema = 0;
    };
} // namespace

    std::vector<std::string> defaultEncoderPreference()
    {
#if defined(_M_ARM64) || defined(__aarch64__)
        return {"h264_rkmpp", "libx264"};
#else
        return {"h264_qsv", "h264_mf", "libx264"};
#endif
    }

    std::vector<std::string> availableH264Encoders()
    {
        std::vector<std::string> out;
        void *it = nullptr;
        const AVCodec *c = nullptr;
        while ((c = av_codec_iterate(&it)))
            if (av_codec_is_encoder(c) && c->type == AVMEDIA_TYPE_VIDEO && c->id == AV_CODEC_ID_H264)
                out.push_back(c->name);
        return out;
    }

    std::unique_ptr<IVideoEncoder> makeEncoder(std::vector<std::pair<std::string, std::string>> *tried)
    {
        auto enc = std::make_unique<FfmpegEncoder>();
        enc->setTried(tried);
        return enc;
    }

    Status convertToYuv(const Frame &frame, int dst_w, int dst_h, bool nv12, std::vector<uint8_t> &out)
    {
        const AVPixelFormat src = toAvFormat(frame.encoding());
        if (src == AV_PIX_FMT_NONE)
            return Status::error(1, "unsupported pixel encoding");
        const AVPixelFormat dst = nv12 ? AV_PIX_FMT_NV12 : AV_PIX_FMT_YUV420P;
        SwsContext *sws = sws_getContext(static_cast<int>(frame.meta().width), static_cast<int>(frame.meta().height),
                                         src, dst_w, dst_h, dst, SWS_BILINEAR, nullptr, nullptr, nullptr);
        if (!sws)
            return Status::error(1, "sws_getContext failed");
        out.resize(static_cast<size_t>(dst_w) * dst_h * 3 / 2);
        const uint8_t *srcSlice[4] = {frame.data(), nullptr, nullptr, nullptr};
        const int srcStride[4] = {static_cast<int>(frame.meta().step), 0, 0, 0};
        uint8_t *dstSlice[4] = {out.data(), out.data() + static_cast<size_t>(dst_w) * dst_h, nullptr, nullptr};
        const int dstStride[4] = {dst_w, dst_w, 0, 0};
        sws_scale(sws, srcSlice, srcStride, 0, static_cast<int>(frame.meta().height), dstSlice, dstStride);
        sws_freeContext(sws);
        return Status::Ok();
    }

    Status convertToBgr(const Frame &frame, int dst_w, int dst_h, std::vector<uint8_t> &out)
    {
        const AVPixelFormat src = toAvFormat(frame.encoding());
        if (src == AV_PIX_FMT_NONE)
            return Status::error(1, "unsupported pixel encoding");
        SwsContext *sws = sws_getContext(static_cast<int>(frame.meta().width), static_cast<int>(frame.meta().height),
                                         src, dst_w, dst_h, AV_PIX_FMT_BGR24, SWS_BILINEAR, nullptr, nullptr, nullptr);
        if (!sws)
            return Status::error(1, "sws_getContext failed");
        out.resize(static_cast<size_t>(dst_w) * dst_h * 3);
        const uint8_t *srcSlice[4] = {frame.data(), nullptr, nullptr, nullptr};
        const int srcStride[4] = {static_cast<int>(frame.meta().step), 0, 0, 0};
        uint8_t *dstSlice[4] = {out.data(), nullptr, nullptr, nullptr};
        const int dstStride[4] = {dst_w * 3, 0, 0, 0};
        sws_scale(sws, srcSlice, srcStride, 0, static_cast<int>(frame.meta().height), dstSlice, dstStride);
        sws_freeContext(sws);
        return Status::Ok();
    }
} // namespace pv::video
