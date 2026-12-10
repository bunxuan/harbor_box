#include "iotbox/business/person/person_inspector.h"
#include "iotbox/core/logx.h"

#include "iotbox/vision/rknn_model.h"
#include "iotbox/vision/yolo_detect.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace iotbox {

struct PersonInspector::Impl {
    PersonInspectorConfig cfg;
    std::vector<std::unique_ptr<vision::RknnModel>> models;
};

PersonInspector::PersonInspector() : impl_(std::make_unique<Impl>()) {}
PersonInspector::~PersonInspector() = default;

bool PersonInspector::load(const PersonInspectorConfig& cfg, std::string& err) {
    impl_->cfg = cfg;
    impl_->models.clear();
    for (const PersonModelSpec& spec : cfg.models) {
        auto m = std::make_unique<vision::RknnModel>();
        if (!m->load(spec.path, err)) {
            logx::warn("", "[person] model load failed: %s (%s)\n",
                         spec.name.c_str(), err.c_str());
            return false;
        }
        if (spec.input > 0 && m->inputW() != spec.input) {
            logx::warn("", "[person] model %s input %dx%d != config %d, 以模型为准\n",
                         spec.name.c_str(), m->inputW(), m->inputH(), spec.input);
        }
        logx::info("", "[person] model %s loaded, input=%dx%d\n",
                    spec.name.c_str(), m->inputW(), m->inputH());
        impl_->models.push_back(std::move(m));
    }
    return true;
}

std::size_t PersonInspector::modelCount() const { return impl_->cfg.models.size(); }

const std::string& PersonInspector::modelName(std::size_t i) const {
    static const std::string kEmpty;
    return i < impl_->cfg.models.size() ? impl_->cfg.models[i].name : kEmpty;
}

bool PersonInspector::findModel(const std::string& name, std::size_t& index) const {
    for (std::size_t i = 0; i < impl_->cfg.models.size(); ++i) {
        if (impl_->cfg.models[i].name == name) { index = i; return true; }
    }
    return false;
}

bool PersonInspector::recognize(const cv::Mat& bgr, std::vector<PersonDetection>& out,
                                const std::vector<std::size_t>& only) {
    out.clear();
    if (bgr.empty() || bgr.type() != CV_8UC3) return false;

    // 只跑指定模型：only 里是 cfg.models 的下标（数量 2~3，线性查足够）
    auto wanted = [&only](std::size_t i) {
        return only.empty() ||
               std::find(only.begin(), only.end(), i) != only.end();
    };

    bool anyRun = false;
    for (std::size_t i = 0; i < impl_->models.size(); ++i) {
        if (!wanted(i)) continue;
        const PersonModelSpec& spec = impl_->cfg.models[i];
        vision::RknnModel& m = *impl_->models[i];
        std::vector<vision::RawOutput> outs;
        if (!m.run(bgr, outs)) {
            logx::warn("", "[person] %s inference failed\n", spec.name.c_str());
            continue;
        }
        anyRun = true;

        const int inW = m.inputW();
        const int inH = m.inputH();
        if (inW != inH) {
            logx::warn("", "[person] %s input %dx%d 非方形，解码按宽高比会失真\n",
                         spec.name.c_str(), inW, inH);
        }
        std::vector<vision::DetBox> dets;
        // Python 是逐类 NMS：head 与 helmet 相互重叠时不能被互相抑制
        vision::decodeDetect(outs, inW, spec.objThreshold, spec.nmsThreshold, dets, true);

        const float sx = static_cast<float>(bgr.cols) / static_cast<float>(inW);
        const float sy = static_cast<float>(bgr.rows) / static_cast<float>(inH);

        for (const vision::DetBox& d : dets) {
            if (d.score < spec.scoreThreshold) continue;
            if (!spec.keepClasses.empty() &&
                std::find(spec.keepClasses.begin(), spec.keepClasses.end(), d.cls) ==
                    spec.keepClasses.end()) {
                continue;
            }
            if (d.cls < 0 || d.cls >= static_cast<int>(spec.labels.size())) continue;
            PersonDetection r;
            r.model = spec.name;
            r.cls = spec.labels[static_cast<std::size_t>(d.cls)];
            r.score = d.score;
            r.x1 = d.x1 * sx;
            r.y1 = d.y1 * sy;
            r.x2 = d.x2 * sx;
            r.y2 = d.y2 * sy;
            out.push_back(r);
        }

        if (std::getenv("IOTBOX_PERSON_DEBUG")) {
            logx::warn("", "[person] %s: %zu raw -> %zu kept (in=%dx%d)\n",
                         spec.name.c_str(), dets.size(),
                         static_cast<std::size_t>(
                             std::count_if(out.begin(), out.end(),
                                           [&](const PersonDetection& p) { return p.model == spec.name; })),
                         inW, inH);
        }
    }
    return anyRun;
}

} // namespace iotbox
