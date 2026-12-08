#include "iotbox/business/inspection/rknn_inspector.h"
#include "iotbox/core/logx.h"

#include "iotbox/driver/driver.h"
#include "iotbox/vision/rknn_model.h"
#include "iotbox/vision/yolo_detect.h"

#include <opencv2/opencv.hpp>
#include <rknn_api.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

namespace iotbox {
// 共用件：RawOutput/DetBox/iou/nms/decodeDetect 来自 yolo_detect.h，
// 一模型一 context 的封装来自 rknn_model.h（原本都塞在本文件匿名空间里）。
using namespace vision;
using Model = RknnModel;

namespace {

const std::vector<std::string> kMeterLabels = {
    "KaiGuanT", "KaiGuanB", "KaiGuanL", "KaiGuanR", "KaiGuanTL", "KaiGuanTR", "KaiGuanBL",
    "KaiGuanBR", "KaiGuanGro", "KaiGuanClo", "KaiGuanErr", "KaiGuanON", "KaiGuanOFF",
    "XuanNiuT", "XuanNiuB", "XuanNiuL", "XuanNiuR", "XuanNiuTL", "XuanNiuTR", "XuanNiuBL",
    "XuanNiuBR", "YiBiao", "DengON", "DengOFF", "YaBanON", "YaBanOFF", "BaShouON",
    "BaShouOFF", "TRIPI", "TRIPO", "TRIPE"
};

// YOLOv8 seg: 13 输出（3 分支各 4 + proto）。返回框/类/分数/每框 mask。
void decodeSeg(const std::vector<RawOutput>& outs, int imgSize, float objThreshold,
               float nmsThreshold, std::vector<DetBox>& boxes, std::vector<cv::Mat>& masks) {
    boxes.clear();
    masks.clear();
    if (outs.size() < 13) return;
    const int branches = 3;
    const int pair = 4;
    const RawOutput& proto = outs.back();
    if (proto.dims.size() != 4) return;
    const int pm = proto.dims[1];
    const int ph = proto.dims[2], pw = proto.dims[3];

    std::vector<DetBox> cand;
    std::vector<std::vector<float>> coeff;
    for (int b = 0; b < branches; ++b) {
        const RawOutput& box = outs[static_cast<std::size_t>(b * pair)];
        const RawOutput& cls = outs[static_cast<std::size_t>(b * pair + 1)];
        const RawOutput& sg  = outs[static_cast<std::size_t>(b * pair + 3)];
        if (box.dims.size() != 4 || cls.dims.size() != 4 || sg.dims.size() != 4) continue;
        const int h = box.dims[2], w = box.dims[3];
        const int nc = cls.dims[1];
        const float strideX = static_cast<float>(imgSize) / static_cast<float>(w);
        const float strideY = static_cast<float>(imgSize) / static_cast<float>(h);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                float best = -std::numeric_limits<float>::infinity();
                int bestCls = -1;
                for (int k = 0; k < nc; ++k) {
                    const float v = cls.data[static_cast<std::size_t>(k) * h * w + y * w + x];
                    if (v > best) { best = v; bestCls = k; }
                }
                if (best < objThreshold) continue;
                float dist[4] = {0, 0, 0, 0};
                for (int side = 0; side < 4; ++side) {
                    float maxv = -std::numeric_limits<float>::infinity();
                    for (int k = 0; k < 16; ++k)
                        maxv = std::max(maxv, box.data[static_cast<std::size_t>(side * 16 + k) * h * w + y * w + x]);
                    float sum = 0, acc = 0;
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

                std::vector<float> cv(static_cast<std::size_t>(pm), 0.f);
                for (int k = 0; k < pm; ++k)
                    cv[static_cast<std::size_t>(k)] = sg.data[static_cast<std::size_t>(k) * h * w + y * w + x];
                cand.push_back(d);
                coeff.push_back(std::move(cv));
            }
        }
    }
    // 按分数排序 + 逐类 NMS（保留 coeff 对齐）
    std::vector<int> order(cand.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return cand[a].score > cand[b].score; });
    std::vector<int> keep;
    for (int idx : order) {
        bool suppressed = false;
        for (int k : keep) {
            if (cand[idx].cls == cand[k].cls && iou(cand[idx], cand[k]) > nmsThreshold) { suppressed = true; break; }
        }
        if (!suppressed) {
            keep.push_back(idx);
            if (keep.size() >= 300) break;
        }
    }

    for (int idx : keep) {
        boxes.push_back(cand[idx]);
        const std::vector<float>& cv = coeff[idx];
        cv::Mat mask(ph, pw, CV_32FC1);
        for (int y = 0; y < ph; ++y) {
            float* row = mask.ptr<float>(y);
            for (int x = 0; x < pw; ++x) {
                float s = 0;
                for (int k = 0; k < pm; ++k)
                    s += cv[static_cast<std::size_t>(k)] * proto.data[static_cast<std::size_t>(k) * ph * pw + y * pw + x];
                row[x] = 1.f / (1.f + std::exp(-s));
            }
        }
        cv::Mat big;
        cv::resize(mask, big, cv::Size(imgSize, imgSize));
        const DetBox& d = cand[idx];
        const int x1 = std::max(0, static_cast<int>(d.x1));
        const int y1 = std::max(0, static_cast<int>(d.y1));
        const int x2 = std::min(imgSize, static_cast<int>(d.x2));
        const int y2 = std::min(imgSize, static_cast<int>(d.y2));
        cv::Mat cropped = cv::Mat::zeros(imgSize, imgSize, CV_32FC1);
        if (x2 > x1 && y2 > y1) {
            big(cv::Rect(x1, y1, x2 - x1, y2 - y1)).copyTo(cropped(cv::Rect(x1, y1, x2 - x1, y2 - y1)));
        }
        masks.push_back(cropped > 0.5f);
    }
}

float angleFromMask(const cv::Mat& mask) {
    std::vector<cv::Point> pts;
    for (int y = 0; y < mask.rows; ++y) {
        const uchar* row = mask.ptr<uchar>(y);
        for (int x = 0; x < mask.cols; ++x)
            if (row[x]) pts.emplace_back(x, y);
    }
    if (pts.size() < 2) return 0.f;
    cv::Vec4f line;
    cv::fitLine(pts, line, cv::DIST_L2, 0, 0.01, 0.01);
    float angle = static_cast<float>(std::atan2(line[1], line[0]) * 180.0 / CV_PI);
    if (angle < 0) angle = 0;   // 与 Python read_angle 的 "angle <= 0 -> 0" 对齐
    return angle;
}

bool decodeFrame(const FrameHandle& fh, FrameBlockPool& pool, cv::Mat& bgr) {
    FrameMeta meta;
    if (!pool.getMeta(fh, meta) || meta.bytesUsed == 0) return false;
    const void* data = pool.map(fh);
    if (!data) return false;
    if (meta.format == FrameFormat::JPEG) {
        cv::Mat raw(1, static_cast<int>(meta.bytesUsed), CV_8UC1, const_cast<void*>(data));
        bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
        return !bgr.empty();
    }
    if (meta.format == FrameFormat::BGR || meta.format == FrameFormat::RGB) {
        if (meta.width == 0 || meta.height == 0) return false;
        bgr = cv::Mat(meta.height, meta.width, CV_8UC3, const_cast<void*>(data),
                      meta.stride ? static_cast<std::size_t>(meta.stride) : cv::Mat::AUTO_STEP).clone();
        if (meta.format == FrameFormat::RGB) cv::cvtColor(bgr, bgr, cv::COLOR_RGB2BGR);
        return true;
    }
    return false;
}

} // namespace

struct RknnInspector::Impl {
    RknnInspectorConfig cfg;
    Model meter;
    Model pointer;
    Model box;
    Model glass;
    bool boxLoaded = false;
    bool glassLoaded = false;
};

RknnInspector::RknnInspector() : impl_(std::make_unique<Impl>()) {}
RknnInspector::~RknnInspector() = default;

bool RknnInspector::load(const RknnInspectorConfig& cfg, std::string& err) {
    impl_->cfg = cfg;
    if (!impl_->meter.load(cfg.meterModel, err)) return false;
    if (impl_->meter.inputW() != cfg.meterInput || impl_->meter.inputH() != cfg.meterInput) {
        // 输入尺寸由模型 attr 决定；配置只作为期望值，不匹配时以模型为准
        impl_->cfg.meterInput = impl_->meter.inputW();
    }
    if (!cfg.pointerModel.empty()) {
        if (!impl_->pointer.load(cfg.pointerModel, err)) return false;
    }
    if (!cfg.boxOpenModel.empty()) {
        if (!impl_->box.load(cfg.boxOpenModel, err)) return false;
        impl_->boxLoaded = true;
    }
    if (!cfg.brokenGlassModel.empty()) {
        if (!impl_->glass.load(cfg.brokenGlassModel, err)) return false;
        impl_->glassLoaded = true;
    }
    return true;
}

void RknnInspector::recognize(int channel, int presetSn, const FrameHandle& frame,
                              FrameBlockPool& pool, std::vector<YyRecognition>& out) {
    (void)channel;
    (void)presetSn;
    out.clear();
    cv::Mat bgr;
    if (!decodeFrame(frame, pool, bgr)) {
        logx::warn("", "[rknn] decode frame failed\n");
        return;
    }

    // 1) 仪表/按钮/压板：灰度三通道 1280
    cv::Mat gray, gray3, meterIn;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    cv::cvtColor(gray, gray3, cv::COLOR_GRAY2BGR);
    cv::resize(gray3, meterIn, cv::Size(impl_->cfg.meterInput, impl_->cfg.meterInput));

    std::vector<RawOutput> meterOut;
    if (!impl_->meter.run(meterIn, meterOut)) {
        logx::warn("", "[rknn] meter inference failed\n");
        return;
    }
    std::vector<DetBox> dets;
    decodeDetect(meterOut, impl_->cfg.meterInput, impl_->cfg.objThreshold, impl_->cfg.nmsThreshold, dets);
    if (std::getenv("IOTBOX_RKNN_DEBUG")) {
        logx::warn("", "[rknn] image=%dx%d meter dets=%zu\n", bgr.cols, bgr.rows, dets.size());
        for (const DetBox& d : dets)
            logx::warn("", "  %s %.3f [%.0f,%.0f,%.0f,%.0f]\n",
                         d.cls >= 0 && d.cls < static_cast<int>(kMeterLabels.size()) ? kMeterLabels[d.cls].c_str() : "?",
                         d.score, d.x1, d.y1, d.x2, d.y2);
    }
    const float sx = static_cast<float>(bgr.cols) / static_cast<float>(impl_->cfg.meterInput);
    const float sy = static_cast<float>(bgr.rows) / static_cast<float>(impl_->cfg.meterInput);
    for (const DetBox& d : dets) {
        if (d.cls < 0 || d.cls >= static_cast<int>(kMeterLabels.size())) continue;
        YyRecognition r;
        r.cls = kMeterLabels[static_cast<std::size_t>(d.cls)];
        r.score = d.score;
        r.x1 = d.x1 * sx; r.y1 = d.y1 * sy;
        r.x2 = d.x2 * sx; r.y2 = d.y2 * sy;
        r.angle = 0.f;
        if (r.cls == "YiBiao" && impl_->pointer.loaded()) {
            // 与 Python 版一样：在 1280 输入域裁 YiBiao，再送入指针分割模型
            const int ex = 10;
            int x1 = std::max(0, static_cast<int>(d.x1) - ex);
            int y1 = std::max(0, static_cast<int>(d.y1) - ex);
            int x2 = std::min(impl_->cfg.meterInput, static_cast<int>(d.x2) + ex);
            int y2 = std::min(impl_->cfg.meterInput, static_cast<int>(d.y2) + ex);
            if (x2 > x1 && y2 > y1) {
                cv::Mat crop = meterIn(cv::Rect(x1, y1, x2 - x1, y2 - y1));
                cv::Mat cropIn;
                cv::resize(crop, cropIn, cv::Size(impl_->cfg.meterInput, impl_->cfg.meterInput));
                std::vector<RawOutput> segOut;
                if (impl_->pointer.run(cropIn, segOut)) {
                    std::vector<DetBox> segBoxes;
                    std::vector<cv::Mat> masks;
                    decodeSeg(segOut, impl_->cfg.meterInput, impl_->cfg.objThreshold,
                              impl_->cfg.nmsThreshold, segBoxes, masks);
                    if (!masks.empty()) r.angle = angleFromMask(masks.front());
                }
            }
        }
        out.push_back(r);
    }

    // 2) 箱门/玻璃：640 彩色检测（模型存在才跑）
    if (impl_->boxLoaded || impl_->glassLoaded) {
        cv::Mat small;
        cv::resize(bgr, small, cv::Size(impl_->cfg.boxInput, impl_->cfg.boxInput));
        struct Extra { Model* m; const char* label; };
        Extra extras[] = {
            {&impl_->box, "box_open"},
            {&impl_->glass, "broken"}
        };
        const float ex = static_cast<float>(bgr.cols) / static_cast<float>(impl_->cfg.boxInput);
        const float ey = static_cast<float>(bgr.rows) / static_cast<float>(impl_->cfg.boxInput);
        for (const Extra& e : extras) {
            if (!e.m->loaded()) continue;
            std::vector<RawOutput> o;
            if (!e.m->run(small, o)) continue;
            std::vector<DetBox> d;
            decodeDetect(o, impl_->cfg.boxInput, impl_->cfg.objThreshold, impl_->cfg.nmsThreshold, d);
            for (const DetBox& b : d) {
                YyRecognition r;
                r.cls = e.label;
                r.score = b.score;
                r.x1 = b.x1 * ex; r.y1 = b.y1 * ey;
                r.x2 = b.x2 * ex; r.y2 = b.y2 * ey;
                out.push_back(r);
            }
        }
    }
}

} // namespace iotbox

