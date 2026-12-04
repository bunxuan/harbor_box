// ecc_offset_estimator.h — 基于 OpenCV ECC 的偏移估计实现（板端/可选目标）
#ifndef IOTBOX_ECC_OFFSET_ESTIMATOR_H
#define IOTBOX_ECC_OFFSET_ESTIMATOR_H

#include "iotbox/vision/offset_estimator.h"

#include <memory>

namespace iotbox {

class EccOffsetEstimator final : public IOffsetEstimator {
public:
    EccOffsetEstimator();
    ~EccOffsetEstimator() override;

    bool estimate(const FrameHandle& frame, FrameBlockPool& pool,
                  const std::string& standardImagePath,
                  float& dx, float& dy) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace iotbox

#endif // IOTBOX_ECC_OFFSET_ESTIMATOR_H
