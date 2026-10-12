#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <mutex>
#include <vector>
#include <iostream>
#include "zenoh.h"
#include "sensor_msgs/msg/Image.hpp"
#include "photonvision_msg_utils.h"
#include <opencv2/opencv.hpp>

static cv::Mat g_frame;
static std::mutex g_mtx;

static void on_sample(z_loaned_sample_t *sample, void * /*arg*/)
{
    z_bytes_reader_t reader = z_bytes_get_reader(z_sample_payload(sample));
    size_t total = z_bytes_reader_remaining(&reader);

    if(total == 0) return;

    std::vector<uint8_t> payload_data(total);
    z_bytes_reader_read(&reader, payload_data.data(), total);

    try {
        sensor_msgs::msg::Image msg = photonvision::deserialize_msg<sensor_msgs::msg::Image>(payload_data);

        if (msg.height() == 0 || msg.width() == 0)
            return;

        int cv_type;
        bool need_rgb2bgr = false;
        
        if (msg.encoding() == "mono8") { cv_type = CV_8UC1; }
        else if (msg.encoding() == "bgr8") { cv_type = CV_8UC3; }
        else if (msg.encoding() == "rgb8") {
            cv_type = CV_8UC3;
            need_rgb2bgr = true;
        }
        else if (msg.encoding().substr(0, 6) == "bayer_") { cv_type = CV_8UC1; }
        else {
            return;
        }

        cv::Mat raw(static_cast<int>(msg.height()), static_cast<int>(msg.width()), cv_type, msg.data().data());
        cv::Mat display;

        if (need_rgb2bgr)
            cv::cvtColor(raw, display, cv::COLOR_RGB2BGR);
        else if (msg.encoding() == "bayer_rggb8")
            cv::cvtColor(raw, display, cv::COLOR_BayerRG2BGR);
        else if (msg.encoding() == "bayer_bggr8")
            cv::cvtColor(raw, display, cv::COLOR_BayerBG2BGR);
        else if (msg.encoding() == "bayer_grbg8")
            cv::cvtColor(raw, display, cv::COLOR_BayerGR2BGR);
        else if (msg.encoding() == "bayer_gbrg8")
            cv::cvtColor(raw, display, cv::COLOR_BayerGB2BGR);
        else
            display = raw.clone();

        std::lock_guard<std::mutex> lk(g_mtx);
        g_frame = std::move(display);
    } catch(const std::exception& e) {
        std::cerr << "Failed to deserialize: " << e.what() << std::endl;
    }
}

int main()
{
    z_owned_config_t cfg;
    z_config_default(&cfg);
    //zc_config_insert_json5(z_config_loan_mut(&cfg), Z_CONFIG_CONNECT_KEY, R"(["tcp/127.0.0.1:7447"])");

    z_owned_session_t session;
    if (z_open(&session, z_move(cfg), NULL) != Z_OK)
    {
        printf("Zenoh open session fail!\n");
        return 1;
    }

    z_owned_closure_sample_t closure;
    z_closure_sample(&closure, on_sample, NULL, NULL);

    z_view_keyexpr_t ke;
    z_view_keyexpr_from_str(&ke, "cameras/left/image/raw");

    z_owned_subscriber_t sub;
    if (z_declare_subscriber(z_loan(session), &sub, z_loan(ke), z_move(closure), NULL) != Z_OK)
    {
        printf("Zenoh declare subscriber fail!\n");
        z_drop(z_move(session));
        return 1;
    }

    printf("Subscribing to 'cameras/left/image/raw'. Press ESC to quit.\n");
    cv::namedWindow("cameras/left/image/raw", cv::WINDOW_AUTOSIZE);

    while (true)
    {
        {
            std::lock_guard<std::mutex> lk(g_mtx);
            if (!g_frame.empty())
                cv::imshow("cameras/left/image/raw", g_frame);
        }
        if (cv::waitKey(30) == 27)
            break;
    }

    cv::destroyAllWindows();
    z_undeclare_subscriber(z_move(sub));
    z_drop(z_move(session));
    return 0;
}
