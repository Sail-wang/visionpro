#include "tag_detector.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

extern "C" {
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <apriltag/tag25h9.h>
#include <apriltag/tag16h5.h>
#include <apriltag/common/zarray.h>
}

#include <opencv2/aruco.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

namespace pv::core
{
    uint8_t familyCode(const std::string &name)
    {
        if (name == "tag25h9") return 1;
        if (name == "tag16h5") return 2;
        return 0; // tag36h11
    }

    namespace
    {
        class Apriltag3Detector final : public ITagDetector
        {
        public:
            ~Apriltag3Detector() override { close(); }

            Status open(const TagDetectorConfig &cfg) override
            {
                close();
                td_ = apriltag_detector_create();
                if (!td_)
                    return Status::error(1, "apriltag_detector_create failed");
                td_->quad_decimate = static_cast<float>(cfg.quad_decimate);
                td_->quad_sigma = static_cast<float>(cfg.quad_sigma);
                td_->nthreads = cfg.nthreads;
                if (cfg.family == "tag25h9")
                    fam_ = tag25h9_create();
                else if (cfg.family == "tag16h5")
                    fam_ = tag16h5_create();
                else
                    fam_ = tag36h11_create();
                if (!fam_)
                {
                    close();
                    return Status::error(1, "family create failed: " + cfg.family);
                }
                apriltag_detector_add_family_bits(td_, fam_, std::min(cfg.max_hamming, 2));
                cfg_ = cfg;
                return Status::Ok();
            }

            void detect(const cv::Mat &gray, std::vector<TagDetection> &out) override
            {
                out.clear();
                if (!td_ || gray.empty() || gray.type() != CV_8UC1)
                    return;
                // image_u8_t 的 width/height/stride 是 const（库约定用 image_u8_create 分配后填充）；
                // 零拷贝：calloc 后用 memcpy 写字段，buf 直接指向 cv::Mat 数据。
                image_u8_t *img = static_cast<image_u8_t *>(calloc(1, sizeof(image_u8_t)));
                if (!img)
                    return;
                const int32_t w = gray.cols, h = gray.rows, st = static_cast<int32_t>(gray.step);
                std::memcpy(const_cast<int32_t *>(&img->width), &w, sizeof(w));
                std::memcpy(const_cast<int32_t *>(&img->height), &h, sizeof(h));
                std::memcpy(const_cast<int32_t *>(&img->stride), &st, sizeof(st));
                img->buf = const_cast<uint8_t *>(gray.data);

                zarray_t *dets = apriltag_detector_detect(td_, img);
                free(img);
                if (!dets)
                    return;
                const int n = zarray_size(dets);
                for (int i = 0; i < n; ++i)
                {
                    apriltag_detection_t *d = nullptr;
                    zarray_get(dets, i, &d);
                    if (!d || d->hamming > cfg_.max_hamming)
                        continue;
                    if (cfg_.min_decision_margin > 0 && d->decision_margin < cfg_.min_decision_margin)
                        continue;
                    TagDetection t;
                    t.id = d->id;
                    t.decision_margin = static_cast<float>(d->decision_margin);
                    t.hamming = d->hamming;
                    t.family = familyCode(cfg_.family);
                    // apriltag 的角点顺序是 [TR, TL, BL, BR]（实测），统一成 TL,TR,BR,BL：
                    // TL=1, TR=0, BR=3, BL=2
                    static const int kMap[4] = {1, 0, 3, 2};
                    for (int k = 0; k < 4; ++k)
                    {
                        t.corners[k * 2] = static_cast<float>(d->p[kMap[k]][0]);
                        t.corners[k * 2 + 1] = static_cast<float>(d->p[kMap[k]][1]);
                    }
                    out.push_back(t);
                }
                apriltag_detections_destroy(dets);
            }

            std::string backendName() const override { return "apriltag3"; }

            void close()
            {
                if (td_)
                    apriltag_detector_destroy(td_);
                td_ = nullptr;
                if (fam_)
                {
                    if (cfg_.family == "tag25h9") tag25h9_destroy(fam_);
                    else if (cfg_.family == "tag16h5") tag16h5_destroy(fam_);
                    else tag36h11_destroy(fam_);
                }
                fam_ = nullptr;
            }

        private:
            apriltag_detector_t *td_ = nullptr;
            apriltag_family_t *fam_ = nullptr;
            TagDetectorConfig cfg_;
        };

        class OpenCvArucoDetector final : public ITagDetector
        {
        public:
            Status open(const TagDetectorConfig &cfg) override
            {
                cv::aruco::PredefinedDictionaryType type;
                if (cfg.family == "tag36h11")
                    type = cv::aruco::DICT_APRILTAG_36h11;
                else if (cfg.family == "tag25h9")
                    type = cv::aruco::DICT_APRILTAG_25h9;
                else if (cfg.family == "tag16h5")
                    type = cv::aruco::DICT_APRILTAG_16h5;
                else
                    return Status::error(1, "unknown family: " + cfg.family);
                dict_ = cv::aruco::getPredefinedDictionary(type);
                params_ = cv::aruco::DetectorParameters();
                det_ = cv::aruco::ArucoDetector(dict_, params_);
                cfg_ = cfg;
                return Status::Ok();
            }

            void detect(const cv::Mat &gray, std::vector<TagDetection> &out) override
            {
                out.clear();
                if (gray.empty())
                    return;
                std::vector<int> ids;
                std::vector<std::vector<cv::Point2f>> corners;
                det_.detectMarkers(gray, corners, ids);
                for (size_t i = 0; i < ids.size(); ++i)
                {
                    TagDetection t;
                    t.id = ids[i];
                    t.family = familyCode(cfg_.family);
                    for (int k = 0; k < 4; ++k)
                    {
                        t.corners[k * 2] = corners[i][k].x;
                        t.corners[k * 2 + 1] = corners[i][k].y;
                    }
                    out.push_back(t);
                }
            }

            std::string backendName() const override { return "opencv_aruco"; }

        private:
            cv::aruco::Dictionary dict_;
            cv::aruco::DetectorParameters params_;
            cv::aruco::ArucoDetector det_;
            TagDetectorConfig cfg_;
        };
    } // namespace

    std::unique_ptr<ITagDetector> makeTagDetector(const std::string &detector)
    {
        if (detector == "opencv_aruco")
            return std::make_unique<OpenCvArucoDetector>();
        return std::make_unique<Apriltag3Detector>();
    }
} // namespace pv::core
