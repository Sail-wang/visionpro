#pragma once
#ifndef PHOTONVISION_FRAME_SINK_H
#define PHOTONVISION_FRAME_SINK_H

// 帧的去向。相机层只依赖这个接口：
// 帧交给谁、存到哪、要不要编码，都由使用方决定（环形 FrameHub / 编码器 / 测试 sink）。
// publish() 拷贝一次句柄；实现方必须存下来或立刻用完，不能丢弃后继续访问。

#include "protocol.h"

namespace pv
{
    class FrameSink
    {
    public:
        virtual ~FrameSink() = default;

        // 由相机回调线程调用；不得阻塞
        virtual void publish(FramePtr frame) = 0;
    };
} // namespace pv

#endif // PHOTONVISION_FRAME_SINK_H
