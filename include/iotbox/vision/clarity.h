// clarity.h — 清晰度估计（Python image_utility.py::get_img_clarity 同口径）
//
//   灰度 -> 四边各去 20%(取中心 80%) -> Laplacian(CV_64F).var()
// 只做"帧 -> 值"，不持有帧；核心库不依赖本文件（无 OpenCV 时清晰度沿用设备元数据）。
#ifndef IOTBOX_CLARITY_H
#define IOTBOX_CLARITY_H

#include "iotbox/business/business.h"

namespace iotbox {

class ClarityEstimator final : public IClarityEstimator {
public:
    bool estimate(const FrameHandle& frame, FrameBlockPool& pool, float& score) override;
};

} // namespace iotbox

#endif // IOTBOX_CLARITY_H
