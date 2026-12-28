// rknn_inspector.h — 真机 RKNN 推理实现（OpenCV 解码 + RKNN + 永耀 YOLOv8 后处理）
//
// 这个头只暴露 PIMPL，避免所有目标都依赖 opencv/rknnrt：
//   - 没装 OpenCV/RKNN 的目标不编译 rknn_inspector.cpp
//   - iotbox_replay 在 RK3588 上才链接它
#ifndef IOTBOX_RKNN_INSPECTOR_H
#define IOTBOX_RKNN_INSPECTOR_H

#include <memory>
#include <string>
#include <vector>

#include "iotbox/business/inspection_judge.h"

namespace iotbox {

struct RknnInspectorConfig {
    std::string meterModel;          // 1280 灰度三通道检测（31 类）
    std::string pointerModel;        // 1280 灰度三通道分割（表计指针）
    std::string boxOpenModel;        // 640 彩色检测（box_open），可空
    std::string brokenGlassModel;    // 640 彩色检测（broken），可空
    int meterInput = 1280;
    int boxInput = 640;
    float objThreshold = 0.25f;
    float nmsThreshold = 0.45f;
};

class RknnInspector final : public IInspector {
public:
    RknnInspector();
    ~RknnInspector() override;

    bool load(const RknnInspectorConfig& cfg, std::string& err);

    InferenceResult recognize(int channel, int presetSn, const FrameHandle& frame,
                              FrameBlockPool& pool) override;
    unsigned supportedTypeMask() const override;
    void fillStageMetrics(std::vector<StageMetrics>& out) const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace iotbox

#endif // IOTBOX_RKNN_INSPECTOR_H
