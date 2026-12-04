// ecc_offset.h — Python image_utility.py::get_img_offset 的 C++ 等价实现
//
// 只做平移 ECC: gray -> resize 0.5 -> crop [12%,85%] -> equalizeHist
// -> findTransformECC(MOTION_TRANSLATION, 500, 1e-8, gaussFiltSize=5)
// -> dx = warp[0,2]/0.5, dy = warp[1,2]/0.5
#ifndef IOTBOX_ECC_OFFSET_H
#define IOTBOX_ECC_OFFSET_H

#include <opencv2/core.hpp>

#include <string>

namespace iotbox {

// 成功返回 true；失败时 dx/dy 置 0，error 若非空写入原因。
bool computeEccOffset(const cv::Mat& standardBgr,
                      const cv::Mat& captureBgr,
                      float& dx, float& dy,
                      double* cc = nullptr,
                      std::string* error = nullptr);

} // namespace iotbox

#endif // IOTBOX_ECC_OFFSET_H
