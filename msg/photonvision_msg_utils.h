#pragma once
#include <vector>
#include <cstdint>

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
