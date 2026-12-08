// rknn_model.h — 一个 RKNN context 的最小封装（加载 / 输入输出属性 / 推理）
//
// 只做"一模型一 context"的裸封装，不做业务映射；巡检和人员各自建自己的模型列表。
// 依赖 rknn_api.h + OpenCV，故只在板端 target（iotbox_rknn）里编译。
#ifndef IOTBOX_RKNN_MODEL_H
#define IOTBOX_RKNN_MODEL_H

#include <rknn_api.h>

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "iotbox/vision/yolo_detect.h"

namespace iotbox {
namespace vision {

class RknnModel {
public:
    RknnModel() = default;
    ~RknnModel();

    RknnModel(const RknnModel&) = delete;
    RknnModel& operator=(const RknnModel&) = delete;

    bool load(const std::string& path, std::string& err);
    bool run(const cv::Mat& bgr, std::vector<RawOutput>& outs);

    bool loaded() const { return loaded_; }
    int  inputW() const { return inputW_; }
    int  inputH() const { return inputH_; }
    const std::string& path() const { return path_; }

private:
    void reset();

    rknn_context ctx_ = 0;
    bool        loaded_ = false;
    std::string path_;
    int         inputW_ = 0;
    int         inputH_ = 0;
    int         nInput_ = 0;
    int         nOutput_ = 0;
    rknn_tensor_attr              inputAttr_{};
    std::vector<rknn_tensor_attr> outputAttrs_;
};

} // namespace vision
} // namespace iotbox

#endif // IOTBOX_RKNN_MODEL_H
