// person_inspector.h — 人员业务的双模型推理（安全帽 + 跌倒）
//
// 与 Python person/head_helmet.py 对齐：
//   head_helmet: 1280 输入，标签 ['head','helmet']，后处理 obj=0.6 之后再按 score>=0.75 筛
//   fall:        320  输入，标签 ['un_know','fall']，只保留 cls==1，不再卡分数
// 两个模型都在同一帧(先 resize 到 capture 尺寸)上跑，框按 img/input 比例映射回原图。
#ifndef IOTBOX_PERSON_INSPECTOR_H
#define IOTBOX_PERSON_INSPECTOR_H

#include <opencv2/core.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace iotbox {

struct PersonModelSpec {
    std::string name;                     // "head_helmet" / "fall"，只用于日志与结果标记
    std::string path;                     // .rknn 路径
    int   input = 0;                      // 0 = 由模型 attr 决定（推荐）
    float objThreshold = 0.6f;            // 解码阶段的最大类分数门限
    float nmsThreshold = 0.45f;
    float scoreThreshold = 0.f;           // 解码之后的额外分数门限
    std::vector<int> keepClasses;         // 空 = 全收；fall 传 {1}
    std::vector<std::string> labels;      // 类别号 -> 名字
};

struct PersonDetection {
    std::string model;                    // 来自哪个模型
    std::string cls;                      // 类别名
    float score = 0.f;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;  // 原图坐标
};

struct PersonInspectorConfig {
    int captureWidth = 960;               // Python 在推理前先把帧 resize 到这里
    int captureHeight = 540;
    std::vector<PersonModelSpec> models;
};

class PersonInspector {
public:
    PersonInspector();
    ~PersonInspector();

    bool load(const PersonInspectorConfig& cfg, std::string& err);

    // —— 模型目录：给"每个摄像头只跑其中几个"用（channels[].models 写名字，这里解析成下标） ——
    std::size_t modelCount() const;
    const std::string& modelName(std::size_t i) const;
    bool findModel(const std::string& name, std::size_t& index) const;   // 找不到返回 false

    // 各模型各自 resize 到自己的 input；框按调用方传入帧的尺寸映射回去。
    // only 为空 = 跑全部；否则只跑给定下标（顺序无关，重复会重复跑）。
    bool recognize(const cv::Mat& bgr, std::vector<PersonDetection>& out,
                   const std::vector<std::size_t>& only = {});

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace iotbox

#endif // IOTBOX_PERSON_INSPECTOR_H
