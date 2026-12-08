#include "iotbox/vision/ecc_offset.h"
#include "iotbox/core/logx.h"

#include "iotbox/vision/image_codec.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iterator>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace iotbox {
namespace {

cv::Mat toGray8(const cv::Mat& src) {
    cv::Mat gray;
    if (src.channels() == 1) {
        gray = src;
    } else if (src.channels() == 4) {
        cv::cvtColor(src, gray, cv::COLOR_BGRA2GRAY);
    } else {
        cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
    }
    if (gray.depth() != CV_8U) {
        cv::Mat tmp;
        gray.convertTo(tmp, CV_8U);
        gray = tmp;
    }
    return gray;
}

bool readFile(const std::string& path, std::vector<unsigned char>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return !out.empty();
}

} // namespace

bool computeEccOffset(const cv::Mat& standardBgr,
                      const cv::Mat& captureBgr,
                      float& dx, float& dy,
                      double* cc,
                      std::string* error) {
    dx = 0.f;
    dy = 0.f;
    if (cc) *cc = 0.0;
    if (standardBgr.empty() || captureBgr.empty()) {
        if (error) *error = "empty image";
        return false;
    }

    cv::Mat std = toGray8(standardBgr);
    cv::Mat tgt = toGray8(captureBgr);
    if (std.empty() || tgt.empty()) {
        if (error) *error = "gray conversion failed";
        return false;
    }

    // Python 在抓图后先 resize 到 nvr_capture_width/height；这里统一到标准图尺寸，
    // 保证 ECC 两个输入同尺寸。标准图通常也是 960x540。
    if (tgt.size() != std.size()) {
        cv::resize(tgt, tgt, std.size(), 0, 0, cv::INTER_LINEAR);
    }

    const double scale = 0.5;
    cv::resize(std, std, cv::Size(), scale, scale, cv::INTER_LINEAR);
    cv::resize(tgt, tgt, cv::Size(), scale, scale, cv::INTER_LINEAR);
    if (std.size() != tgt.size() || std.empty()) {
        if (error) *error = "resized image size mismatch";
        return false;
    }

    const int top = static_cast<int>(std.rows * 0.12);
    const int bottom = static_cast<int>(std.rows * 0.85);
    if (bottom <= top + 1) {
        if (error) *error = "empty crop";
        return false;
    }
    std = std(cv::Range(top, bottom), cv::Range::all()).clone();
    tgt = tgt(cv::Range(top, bottom), cv::Range::all()).clone();

    cv::equalizeHist(std, std);
    cv::equalizeHist(tgt, tgt);

    cv::Mat warp = (cv::Mat_<float>(2, 3) << 1.f, 0.f, 0.f,
                                              0.f, 1.f, 0.f);
    const cv::TermCriteria criteria(
        cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 500, 1e-8);

    double correlation = 0.0;
    try {
        correlation = cv::findTransformECC(
            std, tgt, warp,
            cv::MOTION_TRANSLATION,
            criteria,
            cv::noArray(),
            5);
    } catch (const cv::Exception& e) {
        if (error) *error = e.what();
        return false;
    } catch (const std::exception& e) {
        if (error) *error = e.what();
        return false;
    }

    dx = warp.at<float>(0, 2) / static_cast<float>(scale);
    dy = warp.at<float>(1, 2) / static_cast<float>(scale);
    if (cc) *cc = correlation;
    return true;
}

// ==================================================================
//  EccOffsetEstimator：标准图按路径缓存，抓图从帧池解码后估计
// ==================================================================
struct EccOffsetEstimator::Impl {
    std::mutex mtx;
    std::unordered_map<std::string, cv::Mat> standards;
};

EccOffsetEstimator::EccOffsetEstimator() : impl_(std::make_unique<Impl>()) {}
EccOffsetEstimator::~EccOffsetEstimator() = default;

bool EccOffsetEstimator::estimate(const FrameHandle& frame, FrameBlockPool& pool,
                                  const std::string& standardImagePath,
                                  float& dx, float& dy) {
    dx = 0.f;
    dy = 0.f;
    if (standardImagePath.empty()) return false;

    cv::Mat standard;
    {
        std::lock_guard<std::mutex> g(impl_->mtx);
        auto it = impl_->standards.find(standardImagePath);
        if (it == impl_->standards.end()) {
            std::vector<unsigned char> bytes;
            if (!readFile(standardImagePath, bytes)) {
                logx::warn("", "[offset] standard image not found: %s\n",
                             standardImagePath.c_str());
                return false;
            }
            cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8UC1,
                        bytes.data());
            cv::Mat img = cv::imdecode(raw, cv::IMREAD_COLOR);
            if (img.empty()) {
                logx::warn("", "[offset] decode standard failed: %s\n",
                             standardImagePath.c_str());
                return false;
            }
            it = impl_->standards.emplace(standardImagePath, img).first;
        }
        standard = it->second;   // 浅拷贝；缓存项之后只读
    }

    cv::Mat capture;
    if (!decodeFrameToBgr(frame, pool, capture)) {
        logx::warn("", "[offset] decode capture frame failed\n");
        return false;
    }

    std::string err;
    double cc = 0.0;
    if (!computeEccOffset(standard, capture, dx, dy, &cc, &err)) {
        logx::warn("", "[offset] ECC failed: %s\n", err.c_str());
        return false;
    }

    if (std::getenv("IOTBOX_OFFSET_DEBUG")) {
        logx::warn("", "[offset] %s cc=%.8f dx=%.4f dy=%.4f\n",
                     standardImagePath.c_str(), cc,
                     static_cast<double>(dx), static_cast<double>(dy));
    }
    return true;
}

} // namespace iotbox
