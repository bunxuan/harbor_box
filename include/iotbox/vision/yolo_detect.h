// yolo_detect.h — YOLOv8 检测头输出解码（DFL + NMS）
//
// 巡检（rknn_inspector）和人员（person_inspector）两条业务共用同一套解码：
//   - 输入是 rknn 三尺度输出 [1,64,H,W] + [1,nc,H,W]
//   - DFL 4 边各 16 bin，softmax 取期望；class 输出直接取最大（Python 版不做 sigmoid）
// 与 Python 版唯一的开关是 NMS：Python 是"逐类 NMS"，巡检历史实现是"全局 NMS"。
// 默认保持全局（巡检行为不变），人员传 perClassNms=true 对齐 Python。
#ifndef IOTBOX_YOLO_DETECT_H
#define IOTBOX_YOLO_DETECT_H

#include <vector>

namespace iotbox {
namespace vision {

struct RawOutput {
    std::vector<int>   dims;   // 例如 [1,64,160,160]（4 维）
    std::vector<float> data;   // 已反量化为 float
};

struct DetBox {
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0, score = 0;
    int   cls = -1;
};

float iou(const DetBox& a, const DetBox& b);

// perClass=true 时只在同类之间抑制（Python nms_boxes 的语义）。
void nms(std::vector<DetBox>& boxes, float threshold, bool perClass = false,
         int maxDet = 300);

void decodeDetect(const std::vector<RawOutput>& outs, int imgSize,
                  float objThreshold, float nmsThreshold,
                  std::vector<DetBox>& out, bool perClassNms = false);

} // namespace vision
} // namespace iotbox

#endif // IOTBOX_YOLO_DETECT_H
