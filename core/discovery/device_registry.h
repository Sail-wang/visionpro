#pragma once
#ifndef PV_DEVICE_REGISTRY_H
#define PV_DEVICE_REGISTRY_H

// ============================================================
// 璁惧娉ㄥ唽琛細map<serial, DeviceInfo>锛屼互搴忓垪鍙蜂负涓婚敭銆?
//
//   * SDK 鏋氫妇缁撴灉锛圡V_CC_DEVICE_INFO_LIST锛夌敱 SDK 鎸佹湁涓旈潪绾跨▼瀹夊叏锛?
//     鍙兘鍦ㄦ帶鍒剁嚎绋嬫灇涓撅紝鐒跺悗绔嬪埢娣辨嫹璐濇垚鎴戜滑鑷繁鐨?DeviceInfo 鏀捐繘杩欓噷銆?
//   * 涔嬪悗鎵€鏈夋煡璇㈤兘璧版湰琛紙shared_lock 蹇収璇伙級锛屼笉鍐嶅紩鐢?SDK 鍒楄〃鍐呭瓨銆?
//   * removed 鐨勮澶囦笉浠庤〃閲屽垹闄わ紙淇濈暀 last_seen_ns锛夛紝渚夸簬"閲嶈繛"浜嬩欢甯﹀巻鍙层€?
//   * update() 鍋?diff锛氳緭鍏?鏈鏋氫妇鍑虹幇鐨勮澶囧垪琛?锛岃繑鍥?Removed / Added / Reconnected銆?
//
// 绾跨▼褰掑睘锛歶pdate()/markRemoved() 鍙湪鎺у埗绾跨▼璋冪敤锛沠ind()/all() 鍙浠绘剰绾跨▼璋冪敤銆?
// ============================================================

#include <cstdint>
#include <optional>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace pv::core
{
    enum class DiscoveryKind
    {
        Added,
        Removed,
        Reconnected,
    };

    struct DeviceInfo
    {
        std::string serial;             // 涓婚敭
        std::string vendor = "hik";
        std::string model;
        std::string user_defined_name; // 鐩告満閲岀殑 UserDefinedName锛屼粎浣滄樉绀哄埆鍚?
        std::string transport;          // "usb3" | "gige"
        std::string address;            // usb: 鎬荤嚎/绔彛鍙凤紱gige: IP
        uint64_t first_seen_ns = 0;
        uint64_t last_seen_ns = 0;
        bool present = false; // 鏈€杩戜竴娆℃灇涓炬槸鍚﹀嚭鐜?
        bool ever_seen = false;
    };

    struct DiscoveryEvent
    {
        DiscoveryKind kind;
        DeviceInfo info;
    };

    class DeviceRegistry
    {
    public:
        // 鍙湪鎺у埗绾跨▼璋冪敤銆傝繑鍥炴湰娆?diff 鍑虹殑浜嬩欢锛堥『搴忥細Removed 鍏堛€丄dded/Reconnected 鍚庯級銆?
        std::vector<DiscoveryEvent> update(const std::vector<DeviceInfo> &present, uint64_t now_ns);

        std::optional<DeviceInfo> find(const std::string &sn) const;
        std::vector<DeviceInfo> all() const;         // 蹇収鎷疯礉
        std::vector<DeviceInfo> presentOnly() const; // 蹇収鎷疯礉
        size_t size() const;
        size_t presentCount() const;

        void markRemoved(const std::string &sn, uint64_t now_ns);

    private:
        mutable std::shared_mutex mtx_;
        std::unordered_map<std::string, DeviceInfo> by_serial_;
    };
} // namespace pv::core

#endif // PV_DEVICE_REGISTRY_H

