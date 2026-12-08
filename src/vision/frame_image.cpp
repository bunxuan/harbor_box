#include "iotbox/vision/frame_image.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <vector>

#if defined(IOTBOX_HAVE_FREETYPE)
#include <opencv2/freetype.hpp>
#endif

namespace iotbox {
namespace {

// 与 ecc_offset_estimator.cpp 同一套解码规则：JPEG -> imdecode；BGR/RGB -> 零拷贝视图 clone
bool decodeFrame(const FrameHandle& frame, FrameBlockPool& pool, cv::Mat& bgr) {
    FrameMeta meta;
    if (!pool.getMeta(frame, meta) || meta.bytesUsed == 0) return false;
    const void* data = pool.map(frame);
    if (!data) return false;

    if (meta.format == FrameFormat::JPEG) {
        cv::Mat raw(1, static_cast<int>(meta.bytesUsed), CV_8UC1, const_cast<void*>(data));
        bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
        return !bgr.empty();
    }
    if (meta.format == FrameFormat::BGR || meta.format == FrameFormat::RGB) {
        if (meta.width == 0 || meta.height == 0) return false;
        const std::size_t step = meta.stride ? static_cast<std::size_t>(meta.stride)
                                             : static_cast<std::size_t>(cv::Mat::AUTO_STEP);
        bgr = cv::Mat(meta.height, meta.width, CV_8UC3, const_cast<void*>(data), step).clone();
        if (meta.format == FrameFormat::RGB) cv::cvtColor(bgr, bgr, cv::COLOR_RGB2BGR);
        return true;
    }
    return false;
}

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

// ==================================================================
//  清晰度：灰度 -> 中心 80% -> Laplacian(CV_64F).var()
// ==================================================================
bool ClarityEstimator::estimate(const FrameHandle& frame, FrameBlockPool& pool, float& score) {
    cv::Mat bgr;
    if (!decodeFrame(frame, pool, bgr)) return false;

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

// ==================================================================
//  报告配图：整帧 + 命中框(蓝, 同 Python cv2.rectangle) + 红底白字 -> JPEG q85 -> base64
// ==================================================================
ReportImageEncoder::ReportImageEncoder(std::string fontPath, int jpegQuality)
    : fontPath_(std::move(fontPath)), quality_(jpegQuality) {}

bool ReportImageEncoder::encode(const FrameHandle& frame, FrameBlockPool& pool,
                                bool hasBox, float x1, float y1, float x2, float y2,
                                const std::string& text, std::string& outBase64) {
    outBase64.clear();
    cv::Mat bgr;
    if (!decodeFrame(frame, pool, bgr)) return false;

    cv::Mat canvas = bgr.clone();          // 不改帧池里的原始数据
    if (hasBox) {
        const cv::Point p1(static_cast<int>(x1), static_cast<int>(y1));
        const cv::Point p2(static_cast<int>(x2), static_cast<int>(y2));
        cv::rectangle(canvas, p1, p2, cv::Scalar(255, 0, 0), 2);   // BGR(255,0,0)=蓝, 同 Python

#if defined(IOTBOX_HAVE_FREETYPE)
        if (!text.empty() && !fontPath_.empty()) {
            static thread_local cv::Ptr<cv::freetype::FreeType2> ft;
            if (!ft) {
                ft = cv::freetype::createFreeType2();
                try {
                    ft->loadFontData(fontPath_.c_str(), 0);
                } catch (const cv::Exception& e) {
                    if (!fontWarned_) {
                        std::fprintf(stderr, "[image] load font failed: %s (%s), draw box only\n",
                                     fontPath_.c_str(), e.what());
                        fontWarned_ = true;
                    }
                    ft.reset();
                }
            }
            if (ft) {
                const int fontSize = 12;
                int baseLine = 0;
                const cv::Size ts = ft->getTextSize(text, fontSize, -1, &baseLine);
                int tx = p1.x - 1;
                int ty = p1.y - ts.height - 2;
                if (tx <= 0) tx = p1.x;
                if (ty <= 0) ty = p1.y;
                cv::rectangle(canvas, cv::Point(tx, ty),
                              cv::Point(tx + ts.width, ty + ts.height),
                              cv::Scalar(0, 0, 255), cv::FILLED);     // BGR(0,0,255)=红
                ft->putText(canvas, text, cv::Point(tx, ty + ts.height), fontSize,
                            cv::Scalar(255, 255, 255), -1, cv::LINE_AA, false);
            }
        }
#else
        if (!text.empty() && !fontWarned_) {
            std::fprintf(stderr, "[image] built without freetype, report image draws box only\n");
            fontWarned_ = true;
        }
#endif
    }

    std::vector<unsigned char> jpg;
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, quality_};
    if (!cv::imencode(".jpg", canvas, jpg, params) || jpg.empty()) return false;
    outBase64 = base64(jpg);
    return true;
}

} // namespace iotbox
