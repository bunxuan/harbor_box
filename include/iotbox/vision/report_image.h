// report_image.h — 报告配图（Python image_utility.py::draw_info + compress_frame 同口径）
//
//   整帧 + 命中框(蓝, 同 cv2.rectangle) + 红底白字文案 -> JPEG quality=85 -> base64
// 只做"帧 -> 字符串"，不持有帧；核心库不依赖本文件（无 OpenCV 时报告 image 回落占位串）。
#ifndef IOTBOX_REPORT_IMAGE_H
#define IOTBOX_REPORT_IMAGE_H

#include <string>

#include "iotbox/business/business.h"

namespace iotbox {

class ReportImageEncoder final : public IReportImageEncoder {
public:
    // fontPath 为中文 TTF/TTC；空串表示不画文案（只画框）
    explicit ReportImageEncoder(std::string fontPath = "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
                                int jpegQuality = 85);
    bool encode(const FrameHandle& frame, FrameBlockPool& pool,
                bool hasBox, float x1, float y1, float x2, float y2,
                const std::string& text, std::string& outBase64) override;

private:
    std::string fontPath_;
    int         quality_;
    bool        fontWarned_ = false;
};

} // namespace iotbox

#endif // IOTBOX_REPORT_IMAGE_H
