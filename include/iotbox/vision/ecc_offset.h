// ecc_offset.h — ECC 平移估计：算法 + IOffsetEstimator 的板端实现
//
//   computeEccOffset  = Python image_utility.py::get_img_offset 的 C++ 等价：
//     gray -> resize 0.5 -> crop [12%,85%] -> equalizeHist
//     -> findTransformECC(MOTION_TRANSLATION, 500, 1e-8, gaussFiltSize=5)
//     -> dx = warp[0,2]/0.5, dy = warp[1,2]/0.5
//   EccOffsetEstimator = 缓存标准图 + 从帧池解码抓图 -> 调 computeEccOffset
//
// 接口 IOffsetEstimator 仍单独留在 offset_estimator.h：core 库(business.cpp)要用它，
// 而本头带 opencv2/core.hpp，不能反向污染不编 OpenCV 的目标。
#ifndef IOTBOX_ECC_OFFSET_H
#define IOTBOX_ECC_OFFSET_H

#include <memory>
#include <string>

#include "iotbox/vision/offset_estimator.h"

namespace cv { class Mat; }   // 前向声明: 本头不拉 opencv2/core.hpp, 无 OpenCV 目标也能包含

namespace iotbox {

// 成功返回 true；失败时 dx/dy 置 0，error 若非空写入原因。
bool computeEccOffset(const cv::Mat& standardBgr,
                      const cv::Mat& captureBgr,
                      float& dx, float& dy,
                      double* cc = nullptr,
                      std::string* error = nullptr);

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

#endif // IOTBOX_ECC_OFFSET_H
