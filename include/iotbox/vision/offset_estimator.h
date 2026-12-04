// offset_estimator.h — 采集层可注入的图像偏移估计接口
//
// 核心 iotbox 不依赖 OpenCV；板端用 EccOffsetEstimator 实现，
// 在 PresetCapturer 抓到帧后计算 dx/dy，写回 YyCaptureMeta。
#ifndef IOTBOX_OFFSET_ESTIMATOR_H
#define IOTBOX_OFFSET_ESTIMATOR_H

#include "iotbox/driver/driver.h"

#include <string>

namespace iotbox {

class IOffsetEstimator {
public:
    virtual ~IOffsetEstimator() = default;

    // standardImagePath 为空或估计失败时返回 false；实现方负责日志。
    virtual bool estimate(const FrameHandle& frame, FrameBlockPool& pool,
                          const std::string& standardImagePath,
                          float& dx, float& dy) = 0;
};

} // namespace iotbox

#endif // IOTBOX_OFFSET_ESTIMATOR_H
