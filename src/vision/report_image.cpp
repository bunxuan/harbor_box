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
namespace {

void drawBoxOn(cv::Mat& canvas, const ReportImageBox& box,
               const std::string& fontPath, bool& fontWarned) {
    const cv::Point p1(static_cast<int>(box.x1), static_cast<int>(box.y1));
    const cv::Point p2(static_cast<int>(box.x2), static_cast<int>(box.y2));
    cv::rectangle(canvas, p1, p2, cv::Scalar(255, 0, 0), 2);   // BGR(255,0,0)=蓝, 同 Python

#if defined(IOTBOX_HAVE_FREETYPE)
    if (!box.text.empty() && !fontPath.empty()) {
        static thread_local cv::Ptr<cv::freetype::FreeType2> ft;
        static thread_local std::string loadedPath;
        if (!ft || loadedPath != fontPath) {
            ft = cv::freetype::createFreeType2();
            try {
                ft->loadFontData(fontPath.c_str(), 0);
                loadedPath = fontPath;
            } catch (const cv::Exception& e) {
                if (!fontWarned) {
                    logx::warn("", "[image] load font failed: %s (%s), draw box only\n",
                               fontPath.c_str(), e.what());
                    fontWarned = true;
                }
                ft.reset();
            }
        }
        if (ft) {
            const int fontSize = 12;
            int baseLine = 0;
            const cv::Size ts = ft->getTextSize(box.text, fontSize, -1, &baseLine);
            int tx = p1.x - 1;
            int ty = p1.y - ts.height - 2;
            if (tx <= 0) tx = p1.x;
            if (ty <= 0) ty = p1.y;
            cv::rectangle(canvas, cv::Point(tx, ty),
                          cv::Point(tx + ts.width, ty + ts.height),
                          cv::Scalar(0, 0, 255), cv::FILLED);     // BGR(0,0,255)=红
            ft->putText(canvas, box.text, cv::Point(tx, ty + ts.height), fontSize,
                        cv::Scalar(255, 255, 255), -1, cv::LINE_AA, false);
        }
    }
#else
    if (!box.text.empty() && !fontWarned) {
        logx::warn("", "[image] built without freetype, report image draws box only\n");
        fontWarned = true;
    }
#endif
}

} // namespace

ReportImageEncoder::ReportImageEncoder(std::string fontPath, int jpegQuality)
    : fontPath_(std::move(fontPath)), quality_(jpegQuality) {}

bool ReportImageEncoder::encodeBatch(const FrameHandle& frame, FrameBlockPool& pool,
                                     bool needPlain,
                                     const std::vector<ReportImageBox>& boxes,
                                     std::string& plainOut,
                                     std::vector<std::string>& boxedOut) {
    plainOut.clear();
    boxedOut.assign(boxes.size(), std::string());

    // 一帧只解码一次；后续 plain/各命中框都基于这张只读 bgr。
    cv::Mat bgr;
    if (!decodeFrameToBgr(frame, pool, bgr)) return false;

    bool ok = true;
    if (needPlain) {
        // 无框点/截图点共享这一份编码结果，不 clone。
        if (!jpegBase64(bgr, quality_, plainOut)) ok = false;
    }
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        // 命中点各自 clone 独立画布，绝不污染共享原图。
        cv::Mat canvas = bgr.clone();
        drawBoxOn(canvas, boxes[i], fontPath_, fontWarned_);
        if (!jpegBase64(canvas, quality_, boxedOut[i])) ok = false;
    }
    return ok;
}

} // namespace iotbox