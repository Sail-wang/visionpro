#include "wire.h"

namespace pv::wire
{
    std::vector<uint8_t> encodeTags(const TagObservationArray &hdr, const TagObservation *items)
    {
        TagObservationArray h = hdr;
        h.elem_size = sizeof(TagObservation);
        const size_t payload = (sizeof(TagObservationArray) - sizeof(PvHeader)) + sizeof(TagObservation) * h.count;
        h.header.init(Kind::Tags, hdr.header.seq, static_cast<uint32_t>(payload));
        std::vector<uint8_t> out(sizeof(TagObservationArray) + sizeof(TagObservation) * h.count);
        std::memcpy(out.data(), &h, sizeof(h));
        if (h.count)
            std::memcpy(out.data() + sizeof(TagObservationArray), items, sizeof(TagObservation) * h.count);
        return out;
    }

    bool decodeTags(const uint8_t *data, size_t size, TagObservationArray &hdr, std::vector<TagObservation> &items,
                    std::string *err)
    {
        if (size < sizeof(TagObservationArray))
        {
            if (err)
                *err = "tags: payload too short";
            return false;
        }
        std::memcpy(&hdr, data, sizeof(TagObservationArray));
        if (!hdr.header.validMagic() || hdr.header.kind != static_cast<uint8_t>(Kind::Tags))
        {
            if (err)
                *err = "tags: bad magic/version/kind";
            return false;
        }
        if (hdr.elem_size != sizeof(TagObservation))
        {
            if (err)
                *err = "tags: elem_size mismatch (unsupported layout)";
            return false;
        }
        // count × elem_size 用 64 位算，防溢出
        const uint64_t need = sizeof(TagObservationArray) + static_cast<uint64_t>(hdr.count) * hdr.elem_size;
        if (need > size)
        {
            if (err)
                *err = "tags: count exceeds payload";
            return false;
        }
        items.resize(hdr.count);
        if (hdr.count)
            std::memcpy(items.data(), data + sizeof(TagObservationArray), sizeof(TagObservation) * hdr.count);
        return true;
    }

    std::vector<uint8_t> encodeH264(const H264Segment &seg, const std::vector<std::vector<uint8_t>> &nalus)
    {
        H264Segment h = seg;
        h.nal_count = static_cast<uint16_t>(nalus.size());
        size_t bytes = 0;
        for (const auto &n : nalus)
            bytes += n.size();
        const size_t payload = (sizeof(H264Segment) - sizeof(PvHeader)) + 4 * nalus.size() + bytes;
        h.header.init(Kind::H264, seg.header.seq, static_cast<uint32_t>(payload));
        if (seg.header.flags & kFlagKeyframe)
            h.header.flags |= kFlagKeyframe;

        std::vector<uint8_t> out(sizeof(H264Segment) + 4 * nalus.size() + bytes);
        std::memcpy(out.data(), &h, sizeof(h));
        size_t off = sizeof(H264Segment);
        for (const auto &n : nalus)
        {
            const uint32_t sz = static_cast<uint32_t>(n.size());
            std::memcpy(out.data() + off, &sz, 4);
            off += 4;
        }
        for (const auto &n : nalus)
        {
            if (!n.empty())
                std::memcpy(out.data() + off, n.data(), n.size());
            off += n.size();
        }
        return out;
    }

    bool decodeH264(const uint8_t *data, size_t size, H264Segment &seg, std::vector<std::vector<uint8_t>> &nalus,
                    std::string *err)
    {
        if (size < sizeof(H264Segment))
        {
            if (err)
                *err = "h264: payload too short";
            return false;
        }
        std::memcpy(&seg, data, sizeof(H264Segment));
        if (!seg.header.validMagic() || seg.header.kind != static_cast<uint8_t>(Kind::H264))
        {
            if (err)
                *err = "h264: bad magic/version/kind";
            return false;
        }
        const size_t sizes_bytes = static_cast<size_t>(seg.nal_count) * 4;
        if (sizeof(H264Segment) + sizes_bytes > size)
        {
            if (err)
                *err = "h264: nal table exceeds payload";
            return false;
        }
        std::vector<uint32_t> sizes(seg.nal_count);
        if (seg.nal_count)
            std::memcpy(sizes.data(), data + sizeof(H264Segment), sizes_bytes);
        size_t off = sizeof(H264Segment) + sizes_bytes;
        nalus.resize(seg.nal_count);
        for (uint16_t i = 0; i < seg.nal_count; ++i)
        {
            if (sizes[i] > size - off)
            {
                if (err)
                    *err = "h264: nal data exceeds payload";
                return false;
            }
            nalus[i].assign(data + off, data + off + sizes[i]);
            off += sizes[i];
        }
        return true;
    }

    std::vector<uint8_t> encodeJpeg(const JpegFrame &frame, const uint8_t *jpeg, size_t size)
    {
        JpegFrame h = frame;
        h.data_size = static_cast<uint32_t>(size);
        h.header.init(Kind::Jpeg, frame.header.seq, static_cast<uint32_t>((sizeof(JpegFrame) - sizeof(PvHeader)) + size));
        h.header.flags |= kFlagKeyframe; // 每帧独立可解
        std::vector<uint8_t> out(sizeof(JpegFrame) + size);
        std::memcpy(out.data(), &h, sizeof(h));
        if (size)
            std::memcpy(out.data() + sizeof(JpegFrame), jpeg, size);
        return out;
    }

    bool decodeJpeg(const uint8_t *data, size_t size, JpegFrame &frame, const uint8_t *&jpeg, size_t &jpeg_size,
                    std::string *err)
    {
        if (size < sizeof(JpegFrame))
        {
            if (err)
                *err = "jpeg: payload too short";
            return false;
        }
        std::memcpy(&frame, data, sizeof(JpegFrame));
        if (!frame.header.validMagic() || frame.header.kind != static_cast<uint8_t>(Kind::Jpeg))
        {
            if (err)
                *err = "jpeg: bad magic/version/kind";
            return false;
        }
        if (frame.data_size > size - sizeof(JpegFrame))
        {
            if (err)
                *err = "jpeg: data exceeds payload";
            return false;
        }
        jpeg = data + sizeof(JpegFrame);
        jpeg_size = frame.data_size;
        return true;
    }

    nlohmann::json toJson(const TagObservationArray &hdr, const std::vector<TagObservation> &items)
    {
        nlohmann::json j;
        j["seq"] = hdr.header.seq;
        j["stamp_ns"] = hdr.stamp_ns;
        j["serial"] = getChar(hdr.serial, sizeof(hdr.serial));
        j["clock_valid"] = hdr.clock_valid != 0;
        auto &arr = j["tags"] = nlohmann::json::array();
        for (const auto &t : items)
        {
            nlohmann::json o;
            o["id"] = t.tag_id;
            o["family"] = t.family;
            o["corners"] = std::vector<float>(t.corners, t.corners + 8);
            o["t"] = std::vector<float>(t.t, t.t + 3);
            o["q"] = std::vector<float>(t.q, t.q + 4);
            o["decision_margin"] = t.decision_margin;
            o["reprojection_px"] = t.reprojection_px;
            arr.push_back(std::move(o));
        }
        return j;
    }

    nlohmann::json toJson(const CameraInfo &info)
    {
        return {
            {"serial", getChar(info.serial, sizeof(info.serial))},
            {"stamp_ns", info.stamp_ns},
            {"width", info.width},
            {"height", info.height},
            {"model", info.model == static_cast<uint8_t>(CameraModel::PinholeFov) ? "pinhole_fov" : "pinhole_radtan"},
            {"fx", info.fx},
            {"fy", info.fy},
            {"cx", info.cx},
            {"cy", info.cy},
            {"dist", std::vector<double>(info.dist, info.dist + 4)},
            {"rms_reprojection_px", info.rms_reprojection_px},
            {"clock_valid", info.clock_valid != 0},
        };
    }

    nlohmann::json toJson(const PoseWithCovarianceStamped &pose)
    {
        return {
            {"stamp_ns", pose.stamp_ns},
            {"frame_id", getChar(pose.frame_id, sizeof(pose.frame_id))},
            {"pose", std::vector<double>(pose.pose, pose.pose + 7)},
            {"covariance", std::vector<double>(pose.covariance, pose.covariance + 36)},
        };
    }

    nlohmann::json toJson(const Imu &imu)
    {
        return {
            {"stamp_ns", imu.stamp_ns},
            {"ang_vel", std::vector<double>(imu.ang_vel, imu.ang_vel + 3)},
            {"lin_acc", std::vector<double>(imu.lin_acc, imu.lin_acc + 3)},
        };
    }
} // namespace pv::wire
