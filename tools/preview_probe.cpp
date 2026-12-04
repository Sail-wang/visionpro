// 预览订阅探针：订阅 pv/cameras/+/preview，解 H264Segment，用 ffmpeg 解码验证帧数
#include "libs/wire/wire.h"
#include "libs/zenoh_io/zenoh_io.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
}

using namespace pv;

int main(int argc, char **argv)
{
    const std::string sn = argc > 1 ? argv[1] : "DB0896198";
    const int seconds = argc > 2 ? std::atoi(argv[2]) : 6;
    zenoh_io::Session s;
    zenoh_io::SessionConfig cfg;
    cfg.mode = "peer";
    cfg.multicast_scouting = false;
    cfg.connect = {argc > 3 ? argv[3] : "tcp/127.0.0.1:7447"};
    if (!s.open(cfg).ok())
    {
        std::printf("zenoh open failed\n");
        return 1;
    }
    std::printf("subscriber connected\n");

    std::mutex mtx;
    std::vector<std::vector<uint8_t>> segments;
    std::atomic<uint64_t> frames{0}, keyframes{0}, bytes{0};
    zenoh_io::Subscriber sub;
    const Status dst = sub.declare(s, "pv/cameras/*/preview", [&](const std::string &key, const uint8_t *d, size_t n) {
        wire::H264Segment seg{};
        std::vector<std::vector<uint8_t>> nalus;
        std::string err;
        if (!wire::decodeH264(d, n, seg, nalus, &err))
        {
            std::printf("decode fail: %s\n", err.c_str());
            return;
        }
        frames.fetch_add(1);
        bytes.fetch_add(n);
        if (seg.header.flags & wire::kFlagKeyframe)
            keyframes.fetch_add(1);
        std::lock_guard<std::mutex> lk(mtx);
        if (segments.size() < 2000)
            segments.push_back(std::vector<uint8_t>(d, d + n));
    });
    if (!dst.ok())
    {
        std::printf("subscriber declare failed: %s\n", dst.message.c_str());
        return 4;
    }
    std::printf("subscriber declared, waiting %d s...\n", seconds);
    std::this_thread::sleep_for(std::chrono::seconds(seconds));

    std::printf("received: frames=%llu keyframes=%llu bytes=%llu segments=%zu\n",
                static_cast<unsigned long long>(frames.load()), static_cast<unsigned long long>(keyframes.load()),
                static_cast<unsigned long long>(bytes.load()), segments.size());
    if (segments.empty())
        return 2;

    // 用 ffmpeg 解码验证：拼成 Annex-B 喂给 h264 解码器
    const AVCodec *codec = avcodec_find_decoder(AV_CODEC_ID_H264);
    AVCodecContext *ctx = avcodec_alloc_context3(codec);
    avcodec_open2(ctx, codec, nullptr);
    AVPacket *pkt = av_packet_alloc();
    AVFrame *frm = av_frame_alloc();
    int decoded = 0;
    {
        std::lock_guard<std::mutex> lk(mtx);
        for (auto &seg : segments)
        {
            // 跳过 H264Segment 头部：nal_sizes 表后是 Annex-B？不：我们的段是 NAL 列表，需要重新拼 Annex-B
            wire::H264Segment h{};
            std::vector<std::vector<uint8_t>> nalus;
            std::string err;
            if (!wire::decodeH264(seg.data(), seg.size(), h, nalus, &err))
                continue;
            std::vector<uint8_t> annexb;
            for (auto &n : nalus)
            {
                annexb.insert(annexb.end(), {0, 0, 0, 1});
                annexb.insert(annexb.end(), n.begin(), n.end());
            }
            pkt->data = annexb.data();
            pkt->size = static_cast<int>(annexb.size());
            avcodec_send_packet(ctx, pkt);
            while (avcodec_receive_frame(ctx, frm) >= 0)
                ++decoded;
            av_packet_unref(pkt);
        }
    }
    std::printf("ffmpeg decoded frames: %d\n", decoded);
    av_frame_free(&frm);
    av_packet_free(&pkt);
    avcodec_free_context(&ctx);
    return decoded > 0 ? 0 : 3;
}
