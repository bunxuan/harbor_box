#include "iotbox/vision/ecc_offset_estimator.h"

#include "iotbox/vision/ecc_offset.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace iotbox {
namespace {

bool readFile(const std::string& path, std::vector<unsigned char>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return !out.empty();
}

bool decodeFrame(const FrameHandle& frame, FrameBlockPool& pool, cv::Mat& bgr) {
    FrameMeta meta;
    if (!pool.getMeta(frame, meta) || meta.bytesUsed == 0) return false;
    const void* data = pool.map(frame);
    if (!data) return false;

    if (meta.format == FrameFormat::JPEG) {
        cv::Mat raw(1, static_cast<int>(meta.bytesUsed), CV_8UC1,
                    const_cast<void*>(data));
        bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
        return !bgr.empty();
    }
    if (meta.format == FrameFormat::BGR || meta.format == FrameFormat::RGB) {
        if (meta.width == 0 || meta.height == 0) return false;
        const std::size_t step = meta.stride
            ? static_cast<std::size_t>(meta.stride)
            : static_cast<std::size_t>(cv::Mat::AUTO_STEP);
        bgr = cv::Mat(meta.height, meta.width, CV_8UC3,
                      const_cast<void*>(data), step).clone();
        if (meta.format == FrameFormat::RGB) {
            cv::cvtColor(bgr, bgr, cv::COLOR_RGB2BGR);
        }
        return true;
    }
    return false;
}

} // namespace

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
                std::fprintf(stderr, "[offset] standard image not found: %s\n",
                             standardImagePath.c_str());
                return false;
            }
            cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8UC1,
                        bytes.data());
            cv::Mat img = cv::imdecode(raw, cv::IMREAD_COLOR);
            if (img.empty()) {
                std::fprintf(stderr, "[offset] decode standard failed: %s\n",
                             standardImagePath.c_str());
                return false;
            }
            it = impl_->standards.emplace(standardImagePath, img).first;
        }
        standard = it->second;   // 浅拷贝；缓存项之后只读
    }

    cv::Mat capture;
    if (!decodeFrame(frame, pool, capture)) {
        std::fprintf(stderr, "[offset] decode capture frame failed\n");
        return false;
    }

    std::string err;
    double cc = 0.0;
    if (!computeEccOffset(standard, capture, dx, dy, &cc, &err)) {
        std::fprintf(stderr, "[offset] ECC failed: %s\n", err.c_str());
        return false;
    }

    if (std::getenv("IOTBOX_OFFSET_DEBUG")) {
        std::fprintf(stderr, "[offset] %s cc=%.8f dx=%.4f dy=%.4f\n",
                     standardImagePath.c_str(), cc,
                     static_cast<double>(dx), static_cast<double>(dy));
    }
    return true;
}

} // namespace iotbox
