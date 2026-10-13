#pragma once
#include <vector>
#include <cstdint>
#include <cstring>

// 包含 FastCDR 的必要头文件以实现模板
#include <fastcdr/Cdr.h>
#include <fastcdr/CdrSizeCalculator.hpp>

// 向前声明生成的模板函数，避免编译找不到模板定义
namespace eprosima {
namespace fastcdr {
    template <typename T>
    size_t calculate_serialized_size(eprosima::fastcdr::CdrSizeCalculator& calculator, const T& data, size_t& current_alignment);
    
    template <typename T>
    void serialize(eprosima::fastcdr::Cdr& scdr, const T& data);
    
    template <typename T>
    void deserialize(eprosima::fastcdr::Cdr& cdr, T& data);
}
}

namespace photonvision {

template<typename MsgType>
std::vector<uint8_t> serialize_msg(const MsgType& msg) {
    eprosima::fastcdr::CdrSizeCalculator calculator(eprosima::fastcdr::CdrVersion::XCDRv1);
    size_t current_alignment = 0;
    size_t total = eprosima::fastcdr::calculate_serialized_size(calculator, msg, current_alignment);
    size_t total_with_encapsulation = total + 4; // Add encapsulation header size

    std::vector<uint8_t> buffer(total_with_encapsulation);
    eprosima::fastcdr::FastBuffer fastbuffer((char*)buffer.data(), buffer.size());
    eprosima::fastcdr::Cdr scdr(fastbuffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, eprosima::fastcdr::CdrVersion::XCDRv1);
    
    scdr.serialize_encapsulation();
    eprosima::fastcdr::serialize(scdr, msg);

    return buffer;
}

/**
 * 序列化前缀：序列化 msg 的所有成员，但把最后一个成员（字节序列，如 sensor_msgs::Image::data）
 * 的长度字段改写为 data_len，其内容由调用者紧接在前缀之后提供。
 *
 * 用途：整帧图像数据无需拷贝——前缀（几十字节）+ 图像内存分片直接拼装成一条 Zenoh payload。
 * 前提：msg 的最后一个成员是空的字节序列；空序列在 CDR 流中只占 4 字节长度字段，且位于 buf 末尾。
 * 返回的前缀字节 + 紧随其后的 data_len 字节 == serialize_msg(填好 data 的同一消息)，
 * 该等价关系由 test/cdr_prefix.cpp 逐字节校验。
 */
template<typename MsgType>
std::vector<uint8_t> serialize_msg_prefix(const MsgType& msg, uint32_t data_len) {
    std::vector<uint8_t> buffer = serialize_msg(msg);
    // CDR 使用机器字节序（x86/x64 为小端）
    std::memcpy(buffer.data() + buffer.size() - sizeof(data_len), &data_len, sizeof(data_len));
    return buffer;
}

template<typename MsgType>
MsgType deserialize_msg(const std::vector<uint8_t>& buf) {
    MsgType msg;
    eprosima::fastcdr::FastBuffer fastbuffer((char*)buf.data(), buf.size());
    eprosima::fastcdr::Cdr dcdr(fastbuffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, eprosima::fastcdr::CdrVersion::XCDRv1);
    
    dcdr.read_encapsulation();
    eprosima::fastcdr::deserialize(dcdr, msg);
    
    return msg;
}

} // namespace photonvision
