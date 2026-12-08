#include "iotbox/vision/clarity.h"

#include <opencv2/imgproc.hpp>

#include "iotbox/vision/image_codec.h"

namespace iotbox {

bool ClarityEstimator::estimate(const FrameHandle& frame, FrameBlockPool& pool, float& score) {
    cv::Mat bgr;
    if (!decodeFrameToBgr(frame, pool, bgr)) return false;

    cv::Mat gray;
    if (bgr.channels() == 3) cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    else                     gray = bgr;

    // Python: crop = img[int(h*0.2):int(h*0.8), int(w*0.2):int(w*0.8)]
    const int top    = static_cast<int>(gray.rows * 0.2);
    const int bottom = static_cast<int>(gray.rows * 0.8);
    const int left   = static_cast<int>(gray.cols * 0.2);
    const int right  = static_cast<int>(gray.cols * 0.8);
    if (bottom <= top + 1 || right <= left + 1) return false;
    cv::Mat cropped = gray(cv::Rect(left, top, right - left, bottom - top));

    cv::Mat lap;
    cv::Laplacian(cropped, lap, CV_64F);
    const double mean = cv::mean(lap)[0];
    const double var  = cv::mean(lap.mul(lap))[0] - mean * mean;   // 总体方差, 同 numpy .var()
    score = static_cast<float>(var);
    return true;
}

} // namespace iotbox
