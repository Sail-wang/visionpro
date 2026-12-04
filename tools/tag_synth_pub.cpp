// 合成 tag 观测发布者（SLAM 冒烟）：以固定频率向 pv/cameras/<sn>/tags 发布观测。
// T_tag_cam = (t = (-x,-y,-z), R = I)：SLAM 算 T_cam_map = inv(T_tag_cam) → 相机在 map 系 (x,y,z)，姿态单位。
// 用法：tag_synth_pub <sn> <x> <y> <z> <hz> <seconds>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>

#include "libs/platform/platform.h"
#include "libs/wire/wire.h"
#include "libs/zenoh_io/zenoh_io.h"

int main(int argc, char **argv)
{
    const std::string sn = argc > 1 ? argv[1] : "SYNTH";
    const double x = argc > 2 ? std::atof(argv[2]) : 2.0;
    const double y = argc > 3 ? std::atof(argv[3]) : 0.0;
    const double z = argc > 4 ? std::atof(argv[4]) : 1.0;
    const double hz = argc > 5 ? std::atof(argv[5]) : 100.0;
    const double secs = argc > 6 ? std::atof(argv[6]) : 3.0;

    pv::zenoh_io::SessionConfig cfg;
    cfg.name = "tag-synth-pub";
    cfg.multicast_scouting = false;
    if (argc > 7) cfg.connect = {argv[7]};
    pv::zenoh_io::Session s;
    const pv::Status st = s.open(cfg);
    if (!st.ok())
    {
        std::cerr << "zenoh open failed: " << st.message << std::endl;
        return 1;
    }
    pv::zenoh_io::Publisher pub;
    pub.declare(s, "pv/cameras/" + sn + "/tags", pv::zenoh_io::Qos::DataDrop);

    const int n = static_cast<int>(hz * secs);
    uint64_t seq = 0;
    for (int i = 0; i < n; ++i)
    {
        pv::wire::TagObservationArray hdr{};
        hdr.stamp_ns = static_cast<int64_t>(pv::platform::unixNowNs());
        pv::wire::setChar(hdr.serial, sizeof(hdr.serial), sn);
        hdr.clock_valid = 1;
        hdr.count = 1;
        hdr.header.seq = seq++;
        pv::wire::TagObservation t{};
        t.tag_id = 0;
        t.t[0] = static_cast<float>(-x);
        t.t[1] = static_cast<float>(-y);
        t.t[2] = static_cast<float>(-z);
        t.q[0] = 0.f;
        t.q[1] = 0.f;
        t.q[2] = 0.f;
        t.q[3] = 1.f;
        for (int k = 0; k < 6; ++k)
            t.covariance[k * 6 + k] = 1e-4f;
        const std::vector<uint8_t> bytes = pv::wire::encodeTags(hdr, &t);
        pub.put(bytes);
        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<int>(1e6 / hz)));
    }
    std::cout << "published " << n << " tag arrays" << std::endl;
    return 0;
}
