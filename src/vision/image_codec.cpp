#include "iotbox/vision/image_codec.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <vector>

namespace iotbox {
namespace {

const char kBase64Tab[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string base64(const std::vector<unsigned char>& in) {
    std::string out;
    out.reserve(((in.size() + 2) / 3) * 4);
    std::size_t i = 0;
    for (; i + 2 < in.size(); i += 3) {
        const unsigned v = (static_cast<unsigned>(in[i]) << 16) |
                           (static_cast<unsigned>(in[i + 1]) << 8) |
                           static_cast<unsigned>(in[i + 2]);
        out.push_back(kBase64Tab[(v >> 18) & 0x3F]);
        out.push_back(kBase64Tab[(v >> 12) & 0x3F]);
        out.push_back(kBase64Tab[(v >> 6) & 0x3F]);
        out.push_back(kBase64Tab[v & 0x3F]);
    }
    if (i < in.size()) {
        const unsigned b0 = in[i];
        const unsigned b1 = (i + 1 < in.size()) ? in[i + 1] : 0u;
        const unsigned v = (b0 << 16) | (b1 << 8);
        out.push_back(kBase64Tab[(v >> 18) & 0x3F]);
        out.push_back(kBase64Tab[(v >> 12) & 0x3F]);
        out.push_back(i + 1 < in.size() ? kBase64Tab[(v >> 6) & 0x3F] : '=');
        out.push_back('=');
    }
    return out;
}

} // namespace

std::string base64Encode(const std::vector<unsigned char>& data) { return base64(data); }

bool decodeFrameToBgr(const FrameHandle& frame, FrameBlockPool& pool, cv::Mat& bgr) {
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

bool jpegBase64(const cv::Mat& bgr, int quality, std::string& outBase64) {
    outBase64.clear();
    if (bgr.empty()) return false;
    std::vector<unsigned char> jpg;
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, quality};
    if (!cv::imencode(".jpg", bgr, jpg, params) || jpg.empty()) return false;
    outBase64 = base64(jpg);
    return true;
}

} // namespace iotbox
