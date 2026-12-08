// frame_image.h — 报告配图 / 清晰度的 OpenCV 实现（板端/可选目标）
//
// 对齐现役 Python image_utility.py：
//   · get_img_clarity: 灰度 -> 四边各去 20%(取中心 80%) -> Laplacian(CV_64F).var()
//   · draw_info + compress_frame: 整帧画命中框(蓝)+ 红底白字文案 -> JPEG quality=85 -> base64
//
// 两个实现都只做"帧 -> 值/字符串"，不持有帧；帧由调用方按 FrameBlockPool 规则释放。
// 核心库不依赖本文件：没有 OpenCV 时业务层拿不到实现，清晰度沿用设备元数据、报告 image 回落占位串。
#ifndef IOTBOX_FRAME_IMAGE_H
#define IOTBOX_FRAME_IMAGE_H

#include <string>
#include <vector>

#include "iotbox/business/business.h"

namespace iotbox {

// 通用 base64（报告配图 / 人员告警图共用）
std::string base64Encode(const std::vector<unsigned char>& data);

// 清晰度估计（Python get_img_clarity 同口径）
class ClarityEstimator final : public IClarityEstimator {
public:
    bool estimate(const FrameHandle& frame, FrameBlockPool& pool, float& score) override;
};

// 报告配图编码（Python draw_info + compress_frame 同口径）
class ReportImageEncoder final : public IReportImageEncoder {public:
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

#endif // IOTBOX_FRAME_IMAGE_H
