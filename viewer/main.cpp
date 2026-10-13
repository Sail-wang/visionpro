/**
 * 图像查看器：订阅相机发布的话题并用 OpenCV 显示
 *
 * 全部资源（Session / Subscriber / 显示缓存）都用 RAII 类型持有，
 * 中途退出或异常都不会遗漏清理；订阅到的 payload 直接借用，不做额外中转。
 */

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "zenoh.hxx"
using namespace zenoh;

#include <opencv2/opencv.hpp>

#include "sensor_msgs/msg/Image.hpp"
#include "photonvision_msg_utils.h"

namespace
{
    // 默认订阅的话题；可用命令行参数覆盖（例如 cameras/**/image/raw）
    constexpr const char *kDefaultKeyExpr = "cameras/left/image/raw";

    // 显示缓存：订阅线程写入、UI 线程读取，用互斥量 + 拷贝替代全局变量
    class FrameBuffer
    {
    public:
        void set(cv::Mat frame)
        {
            std::lock_guard<std::mutex> lk(mtx_);
            frame_ = std::move(frame);
        }

        // 取一份最新帧（没有新帧时返回空 Mat）
        cv::Mat latest() const
        {
            std::lock_guard<std::mutex> lk(mtx_);
            return frame_.clone();
        }

    private:
        mutable std::mutex mtx_;
        cv::Mat frame_;
    };

    // sensor_msgs/Image -> 可显示的 BGR Mat；不支持的编码返回空 Mat
    cv::Mat ToDisplayImage(const sensor_msgs::msg::Image &msg)
    {
        if (msg.height() == 0 || msg.width() == 0 || msg.data().empty())
            return {};

        const std::string &encoding = msg.encoding();
        const int height = static_cast<int>(msg.height());
        const int width = static_cast<int>(msg.width());

        int cv_type = 0;
        if (encoding == "mono8" || encoding.rfind("bayer_", 0) == 0)
            cv_type = CV_8UC1;
        else if (encoding == "bgr8" || encoding == "rgb8")
            cv_type = CV_8UC3;
        else
            return {};

        const cv::Mat raw(height, width, cv_type, const_cast<uint8_t *>(msg.data().data()));

        cv::Mat display;
        if (encoding == "bgr8")
            display = raw.clone();
        else if (encoding == "rgb8")
            cv::cvtColor(raw, display, cv::COLOR_RGB2BGR);
        else if (encoding == "bayer_rggb8")
            cv::cvtColor(raw, display, cv::COLOR_BayerRG2BGR);
        else if (encoding == "bayer_bggr8")
            cv::cvtColor(raw, display, cv::COLOR_BayerBG2BGR);
        else if (encoding == "bayer_grbg8")
            cv::cvtColor(raw, display, cv::COLOR_BayerGR2BGR);
        else if (encoding == "bayer_gbrg8")
            cv::cvtColor(raw, display, cv::COLOR_BayerGB2BGR);
        else
            display = raw.clone();

        return display;
    }

    void OnSample(Sample &sample, FrameBuffer &buffer, std::atomic<uint64_t> &received)
    {
        // 发布者停机时会发出 DELETE 通告（无 payload），以及同一 key 上的 CameraInfo
        if (sample.get_kind() == Z_SAMPLE_KIND_DELETE)
            return;

        try
        {
            const std::vector<uint8_t> payload = sample.get_payload().as_vector();
            if (payload.size() < 4096)
                return; // CameraInfo 等同 key 的小消息

            cv::Mat display = ToDisplayImage(photonvision::deserialize_msg<sensor_msgs::msg::Image>(payload));
            if (!display.empty())
            {
                buffer.set(std::move(display));
                ++received;
            }
        }
        catch (const std::exception &e)
        {
            printf("Failed to handle sample: %s\n", e.what());
        }
    }
} // namespace

int main(int argc, char **argv)
{
    // 用法: photonvision_viewer [<key expr>] [--seconds N]
    //   key expr 默认 cameras/left/image/raw，可用通配符如 cameras/**/image/raw
    //   --seconds N 表示 N 秒后自动退出（无界面/冒烟测试用），不指定则等到按 ESC
    std::string key_expr = kDefaultKeyExpr;
    double run_seconds = 0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--seconds" && i + 1 < argc)
            run_seconds = std::atof(argv[++i]);
        else
            key_expr = arg;
    }

    auto config = Config::create_default();
    // config.insert_json5("connect/endpoints", R"(["tcp/127.0.0.1:7447"])");

    Session session = Session::open(std::move(config));

    FrameBuffer buffer;
    std::atomic<uint64_t> received{0};
    const KeyExpr key(key_expr);
    auto on_sample = [&buffer, &received](Sample &sample) { OnSample(sample, buffer, received); };
    auto on_drop = []() {};
    auto subscriber = session.declare_subscriber(key, std::move(on_sample), std::move(on_drop));

    const std::string title(key.as_string_view());
    printf("Subscribing to '%s'. Press ESC to quit.\n", title.c_str());
    cv::namedWindow(title, cv::WINDOW_AUTOSIZE);

    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int64_t>(run_seconds * 1000));
    bool running = true;
    while (running)
    {
        const cv::Mat frame = buffer.latest();
        if (!frame.empty())
            cv::imshow(title, frame);

        running = cv::waitKey(30) != 27;
        if (run_seconds > 0 && std::chrono::steady_clock::now() >= deadline)
            running = false;
    }

    cv::destroyAllWindows();
    printf("received %llu frame(s)\n", (unsigned long long)received.load());
    return 0; // subscriber / session 析构时自动撤销
}
