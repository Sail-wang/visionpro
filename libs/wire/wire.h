#pragma once
#ifndef PHOTONVISION_WIRE_H
#define PHOTONVISION_WIRE_H

// ============================================================
// 热路径线格式：#pragma pack(1) POD，定宽字段，统一 PvHeader。
//
// 规则（docs/architecture/50-messages.md §4.2）：
//   * 只允许定宽类型；禁止 std::string / std::vector / 指针 / 虚函数。
//   * 只追加字段，不删除、不改类型、不改顺序；变长数组消息带 elem_size。
//   * 字段只用 memcpy 访问（ARM 上未对齐访问会崩）。
//   * 小端序；PvHeader.flags bit0 = little_endian(=1)。
// 对应的 IDL 见 idl/pv_msgs/msg/*.idl（字段一一对应，IDL 是文档来源）。
// ============================================================

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

#include <nlohmann/json.hpp>

namespace pv::wire
{
    inline constexpr char kMagic[4] = {'P', 'V', 'M', '1'};
    inline constexpr uint8_t kVersion = 1;

    enum class Kind : uint8_t
    {
        Tags = 1,
        Imu = 2,
        Odom = 3,
        Pose = 4,
        CameraInfo = 5,
        H264 = 6,
        Jpeg = 7,
    };

    enum Flags : uint8_t
    {
        kFlagLittleEndian = 0x01,
        kFlagCrc32 = 0x02,
        kFlagKeyframe = 0x04,
    };

#pragma pack(push, 1)
    struct PvHeader
    {
        char magic[4];
        uint8_t version;
        uint8_t kind;
        uint8_t flags;
        uint8_t reserved;
        uint32_t payload_len; // 头部之后字节数（不含 crc）
        uint64_t seq;         // 发送方单调递增

        void init(Kind k, uint64_t seq_, uint32_t payload_len_)
        {
            std::memcpy(magic, kMagic, 4);
            version = kVersion;
            kind = static_cast<uint8_t>(k);
            flags = kFlagLittleEndian;
            reserved = 0;
            payload_len = payload_len_;
            seq = seq_;
        }
        bool validMagic() const { return std::memcmp(magic, kMagic, 4) == 0 && version == kVersion; }
    };
    static_assert(sizeof(PvHeader) == 20);
    static_assert(std::is_trivially_copyable_v<PvHeader>);

    // ---------- tags ----------
    struct TagObservation
    {
        int32_t tag_id;
        uint8_t family; // 0=36h11 1=25h9 2=16h5
        uint8_t reserved[3];
        float corners[8]; // TL,TR,BR,BL 的 (u,v)
        float t[3];       // 相机光学系平移 (m)
        float q[4];       // x,y,z,w
        float covariance[36]; // 6x6 行优先
        float decision_margin;
        float reprojection_px;
    };
    static_assert(sizeof(TagObservation) == 220);
    static_assert(std::is_trivially_copyable_v<TagObservation>);

    struct TagObservationArray
    {
        PvHeader header;
        int64_t stamp_ns;
        char serial[32];
        uint32_t count;
        uint32_t elem_size;
        uint8_t clock_valid;
        uint8_t pad[3];
        // TagObservation[count] 紧随其后
    };
    static_assert(sizeof(TagObservationArray) - sizeof(PvHeader) == 52);
    static_assert(std::is_trivially_copyable_v<TagObservationArray>);

    // ---------- imu ----------
    struct Imu
    {
        PvHeader header;
        int64_t stamp_ns;
        double ang_vel[3]; // rad/s，机体坐标系
        double lin_acc[3]; // m/s²，机体坐标系
    };

    // ---------- odom ----------
    struct Odometry
    {
        PvHeader header;
        int64_t stamp_ns;
        double pose[7];  // x y z qx qy qz qw
        double twist[6]; // vx vy vz wx wy wz
        double covariance[36];
    };

    // ---------- pose ----------
    struct PoseWithCovarianceStamped
    {
        PvHeader header;
        int64_t stamp_ns;
        char frame_id[32]; // "map" | "odom"
        double pose[7];
        double covariance[36]; // 6x6，顺序 x y z rx ry rz
    };

    // ---------- camera info ----------
    enum class CameraModel : uint8_t
    {
        PinholeRadtan = 0,
        PinholeFov = 1
    };

    struct CameraInfo
    {
        PvHeader header;
        int64_t stamp_ns;
        char serial[32];
        uint16_t width;
        uint16_t height;
        uint8_t model; // CameraModel
        uint8_t pad[3];
        double fx, fy, cx, cy;
        double dist[4]; // radtan: k1 k2 p1 p2；fov: [omega,0,0,0]
        double rms_reprojection_px;
        uint8_t clock_valid;
        uint8_t pad2[7];
    };

    // ---------- h264 ----------
    struct H264Segment
    {
        PvHeader header;  // kind=H264, flags.bit2 = 以 IDR 开头
        int64_t stamp_ns; // 该段首帧采集时刻
        char serial[32];
        uint16_t width, height, fps;
        uint16_t nal_count;
        // uint32_t nal_sizes[nal_count]
        // uint8_t data[]
    };

    // ---------- jpeg（MJPEG 预览：每帧独立，没有参考链，丢帧不会花屏）----------
    struct JpegFrame
    {
        PvHeader header; // kind=Jpeg；每帧都是关键帧
        int64_t stamp_ns;
        uint16_t width, height;
        uint32_t data_size;
        // uint8_t data[data_size]
    };
#pragma pack(pop)

    static_assert(std::is_trivially_copyable_v<Imu>);
    static_assert(std::is_trivially_copyable_v<Odometry>);
    static_assert(std::is_trivially_copyable_v<PoseWithCovarianceStamped>);
    static_assert(std::is_trivially_copyable_v<CameraInfo>);
    static_assert(std::is_trivially_copyable_v<H264Segment>);
    static_assert(std::is_trivially_copyable_v<JpegFrame>);

    // ------------------------------------------------------------
    // 编解码。decode 校验 magic / version / payload_len / elem_size / 越界。
    // ------------------------------------------------------------
    template <typename T>
    void fillHeader(T &msg, Kind kind, uint64_t seq, uint32_t payload_len)
    {
        msg.header.init(kind, seq, payload_len);
    }

    // 固定大小消息：整个 T 就是一个 payload
    template <typename T>
    std::vector<uint8_t> encodeFixed(const T &msg)
    {
        static_assert(std::is_trivially_copyable_v<T>);
        std::vector<uint8_t> out(sizeof(T));
        std::memcpy(out.data(), &msg, sizeof(T));
        return out;
    }

    template <typename T>
    bool decodeFixed(const uint8_t *data, size_t size, T &out, std::string *err)
    {
        static_assert(std::is_trivially_copyable_v<T>);
        if (size < sizeof(PvHeader))
        {
            if (err)
                *err = "payload too short for header";
            return false;
        }
        PvHeader h;
        std::memcpy(&h, data, sizeof(h));
        if (!h.validMagic())
        {
            if (err)
                *err = "bad magic/version";
            return false;
        }
        if (size < sizeof(T))
        {
            if (err)
                *err = "payload truncated";
            return false;
        }
        std::memcpy(&out, data, sizeof(T));
        return true;
    }

    // 变长 tags：头部 + count 个元素
    std::vector<uint8_t> encodeTags(const TagObservationArray &hdr, const TagObservation *items);
    bool decodeTags(const uint8_t *data, size_t size, TagObservationArray &hdr, std::vector<TagObservation> &items,
                    std::string *err);

    // H.264 段：header + nal_sizes + data
    std::vector<uint8_t> encodeH264(const H264Segment &seg, const std::vector<std::vector<uint8_t>> &nalus);
    bool decodeH264(const uint8_t *data, size_t size, H264Segment &seg, std::vector<std::vector<uint8_t>> &nalus,
                    std::string *err);

    // JPEG 帧：header + 原始 JPEG 字节
    std::vector<uint8_t> encodeJpeg(const JpegFrame &frame, const uint8_t *jpeg, size_t size);
    bool decodeJpeg(const uint8_t *data, size_t size, JpegFrame &frame, const uint8_t *&jpeg, size_t &jpeg_size,
                    std::string *err);

    // JSON 镜像（低频，给前端 / 人看）
    nlohmann::json toJson(const TagObservationArray &hdr, const std::vector<TagObservation> &items);
    nlohmann::json toJson(const CameraInfo &info);
    nlohmann::json toJson(const PoseWithCovarianceStamped &pose);
    nlohmann::json toJson(const Imu &imu);

    inline void setChar(char *dst, size_t cap, const std::string &s)
    {
        std::memset(dst, 0, cap);
        const size_t n = s.size() < cap ? s.size() : cap - 1;
        std::memcpy(dst, s.data(), n);
    }
    inline std::string getChar(const char *src, size_t cap)
    {
        size_t n = 0;
        while (n < cap && src[n])
            ++n;
        return std::string(src, n);
    }
} // namespace pv::wire

#endif // PHOTONVISION_WIRE_H
