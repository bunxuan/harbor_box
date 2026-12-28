// report_image.h — 报告配图（Python image_utility.py::draw_info + compress_frame 同口径）
//
//   一帧只解码一次；无框原图 plain 编一份复用；命中点在 clone 图上画框+文案 -> JPEG quality=85 -> base64。
// 只做"帧 -> 字符串"，不持有帧；核心库不依赖本文件（无 OpenCV 时报告 image 回落占位串）。
#ifndef IOTBOX_REPORT_IMAGE_H
#define IOTBOX_REPORT_IMAGE_H

#include <string>
#include <vector>

#include "iotbox/business/business.h"

namespace iotbox {

class ReportImageEncoder final : public IReportImageEncoder {
public:
    // fontPath 为中文 TTF/TTC；空串表示不画文案（只画框）
    explicit ReportImageEncoder(std::string fontPath = "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
                                int jpegQuality = 85);
    bool encodeBatch(const FrameHandle& frame, FrameBlockPool& pool,
                     bool needPlain,
                     const std::vector<ReportImageBox>& boxes,
                     std::string& plainOut,
                     std::vector<std::string>& boxedOut) override;

private:
    std::string fontPath_;
    int         quality_;
    bool        fontWarned_ = false;
};

} // namespace iotbox

#endif // IOTBOX_REPORT_IMAGE_H