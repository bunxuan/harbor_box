#include "iotbox/vision/report_image.h"
#include "iotbox/core/logx.h"

#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <vector>

#include "iotbox/vision/image_codec.h"

#if defined(IOTBOX_HAVE_FREETYPE)
#include <opencv2/freetype.hpp>
#endif

namespace iotbox {

ReportImageEncoder::ReportImageEncoder(std::string fontPath, int jpegQuality)
    : fontPath_(std::move(fontPath)), quality_(jpegQuality) {}

bool ReportImageEncoder::encode(const FrameHandle& frame, FrameBlockPool& pool,
                                bool hasBox, float x1, float y1, float x2, float y2,
                                const std::string& text, std::string& outBase64) {
    outBase64.clear();
    cv::Mat bgr;
    if (!decodeFrameToBgr(frame, pool, bgr)) return false;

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
                        logx::warn("", "[image] load font failed: %s (%s), draw box only\n",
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
            logx::warn("", "[image] built without freetype, report image draws box only\n");
            fontWarned_ = true;
        }
#endif
    }

    return jpegBase64(canvas, quality_, outBase64);
}

} // namespace iotbox
