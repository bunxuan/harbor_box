#include "iotbox/vision/yolo_detect.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace iotbox {
namespace vision {

float iou(const DetBox& a, const DetBox& b) {
    const float xx1 = std::max(a.x1, b.x1);
    const float yy1 = std::max(a.y1, b.y1);
    const float xx2 = std::min(a.x2, b.x2);
    const float yy2 = std::min(a.y2, b.y2);
    const float w = std::max(0.f, xx2 - xx1 + 1e-5f);
    const float h = std::max(0.f, yy2 - yy1 + 1e-5f);
    const float inter = w * h;
    const float aa = std::max(0.f, a.x2 - a.x1) * std::max(0.f, a.y2 - a.y1);
    const float bb = std::max(0.f, b.x2 - b.x1) * std::max(0.f, b.y2 - b.y1);
    return inter / (aa + bb - inter + 1e-6f);
}

void nms(std::vector<DetBox>& boxes, float threshold, bool perClass, int maxDet) {
    std::sort(boxes.begin(), boxes.end(),
              [](const DetBox& a, const DetBox& b) { return a.score > b.score; });
    std::vector<DetBox> keep;
    for (const DetBox& b : boxes) {
        bool suppressed = false;
        for (const DetBox& k : keep) {
            if (perClass && b.cls != k.cls) continue;   // 逐类：不同类不互相抑制
            if (iou(b, k) > threshold) { suppressed = true; break; }
        }
        if (!suppressed) {
            keep.push_back(b);
            if (static_cast<int>(keep.size()) >= maxDet) break;
        }
    }
    boxes.swap(keep);
}

// 把 [1,64,H,W] 的 DFL 输出解码成像素框；classes 输出按 Python 版原样取最大类。
void decodeDetect(const std::vector<RawOutput>& outs, int imgSize, float objThreshold,
                  float nmsThreshold, std::vector<DetBox>& out, bool perClassNms) {
    out.clear();
    const int branches = 3;
    if (outs.size() < static_cast<std::size_t>(branches * 3)) return;
    const int pair = static_cast<int>(outs.size()) / branches;
    std::vector<DetBox> cand;

    for (int b = 0; b < branches; ++b) {
        const RawOutput& box = outs[static_cast<std::size_t>(b * pair)];
        const RawOutput& cls = outs[static_cast<std::size_t>(b * pair + 1)];
        if (box.dims.size() != 4 || cls.dims.size() != 4) continue;
        const int h = box.dims[2], w = box.dims[3];
        const int c = box.dims[1];
        const int nc = cls.dims[1];
        if (c != 64 || cls.dims[2] != h || cls.dims[3] != w) continue;
        const float strideX = static_cast<float>(imgSize) / static_cast<float>(w);
        const float strideY = static_cast<float>(imgSize) / static_cast<float>(h);

        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                // class 最大分数（Python 版不做 sigmoid，按模型输出直接取）
                float best = -std::numeric_limits<float>::infinity();
                int bestCls = -1;
                for (int k = 0; k < nc; ++k) {
                    const float v = cls.data[static_cast<std::size_t>(k) * h * w + y * w + x];
                    if (v > best) { best = v; bestCls = k; }
                }
                if (best < objThreshold) continue;

                // DFL: 4 边各 16 个 bin，softmax 后取期望
                float dist[4] = {0, 0, 0, 0};
                for (int side = 0; side < 4; ++side) {
                    float maxv = -std::numeric_limits<float>::infinity();
                    for (int k = 0; k < 16; ++k)
                        maxv = std::max(maxv, box.data[static_cast<std::size_t>(side * 16 + k) * h * w + y * w + x]);
                    float sum = 0;
                    float acc = 0;
                    for (int k = 0; k < 16; ++k) {
                        const float e = std::exp(box.data[static_cast<std::size_t>(side * 16 + k) * h * w + y * w + x] - maxv);
                        sum += e;
                        acc += e * static_cast<float>(k);
                    }
                    dist[side] = acc / (sum + 1e-6f);
                }
                const float cx = static_cast<float>(x) + 0.5f;
                const float cy = static_cast<float>(y) + 0.5f;
                DetBox d;
                d.x1 = (cx - dist[0]) * strideX;
                d.y1 = (cy - dist[1]) * strideY;
                d.x2 = (cx + dist[2]) * strideX;
                d.y2 = (cy + dist[3]) * strideY;
                d.score = best;
                d.cls = bestCls;
                cand.push_back(d);
            }
        }
    }
    nms(cand, nmsThreshold, perClassNms);
    out.swap(cand);
}

} // namespace vision
} // namespace iotbox
