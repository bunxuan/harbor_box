// inspection_judge.h — 巡检判定器（harbor_box 适配 · M2 仿真闭环）
//
// 把现役 Python 版 smart_inspect_new.py 的 process_result 判定逻辑移植为框架内的纯函数模块：
//   · type 1/2/3（仪表/开关/按钮灯）：识别框中心 相对标定框中心 做偏移对齐 + 最近距离匹配（≤60px）；
//   · type 4（箱门）/ type 5（门窗）：box_open / broken 类别直判；
//     —— Python 版 type5 分支把结果写进了 has_door_open，导致"门窗破碎永远报未检测到"，
//        本移植已修复（ADAPTATION.md 已知 bug #1）；
//   · YiBiao 仪表：指针角度 angle/90*range 换算读数（angle<15 视为 0）；
//   · replaceText 结果替换表：优先于内置映射（"tag:替换文本;tag2:文本2"，含 tag 的首个条目生效）；
//   · type → 永耀 alarm_type 映射与中文文案全量移植（convertReadResult）。
//
// 坐标约定与 Python 版一致：像素域（非归一化），识别框先减去图像偏移 offset 再与标定框比对。
// 产出 JudgeResult → assembleYyReport 组装归一报告（snake_case，与 YongYaoCodec::encode 输入约定
// 一致）→ 上行走 evt/inspection-report。本模块不依赖任何框架运行时，可独立单测。
#ifndef IOTBOX_INSPECTION_JUDGE_H
#define IOTBOX_INSPECTION_JUDGE_H

#include <string>
#include <unordered_map>
#include <vector>

#include "iotbox/driver/driver.h"      // FrameHandle/FrameBlockPool(推理接口签名)
#include "iotbox/core/json.h"
#include "iotbox/core/metrics.h"       // StageMetrics(可选内部阶段耗时)

namespace iotbox {

// —— 标定信息（对应永耀侧 calibration.json 的一条记录）——
struct YyCalibration {
    // 1 仪表 / 2 开关 / 3 按钮灯 / 4 箱门 / 5 门窗破碎(直判)
    // 6 渗漏油 / 7 金属锈蚀 / 8 部件表面油污 / 9 绝缘子破裂(均为直判类)
    int   type = 0;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // 标定框（像素）
    float range = 0;                // 仪表量程
    std::string replaceText;        // 结果替换表 "tag:文本;tag2:文本2"
    std::string standardImg;        // 标准图标签（偏移对齐用）
    int   presetSn = 0;             // 本地真实预置位号
    int   busId = 0;                // 业务预置位 ID
    int   localChannel = 0;         // 本地通道（新协议按"预置位+算法"选点时要按通道过滤）
};

// —— 推理执行状态：失败必须与“正常未检出”分开 ——
enum class InferenceStatus {
    Success = 0,          // 模型都跑完（允许没有目标框，即正常未检出）
    DecodeFailed,         // 帧解码失败，整帧不可用
    ModelUnavailable,     // 所需模型未加载/未配置
    ExecutionFailed,      // 模型执行失败
    PartialFailure        // 部分模型失败；failedTypeMask 标记受影响的标定类型
};

inline const char* inferenceStatusName(InferenceStatus s) {
    switch (s) {
        case InferenceStatus::Success:          return "Success";
        case InferenceStatus::DecodeFailed:     return "DecodeFailed";
        case InferenceStatus::ModelUnavailable: return "ModelUnavailable";
        case InferenceStatus::ExecutionFailed:  return "ExecutionFailed";
        case InferenceStatus::PartialFailure:   return "PartialFailure";
    }
    return "Unknown";
}

// 一次识别输出（对应 Python 版 instrument.predict 的结果）
struct YyRecognition {
    std::string cls;                // 类别：KaiGuanOFF / DengON / YiBiao / box_open / broken ...
    float score = 0;                // 置信度 [0,1]
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // 识别框（像素）
    float angle = 0;                // 指针角度（仅 YiBiao 用）
    bool  angleValid = true;        // 指针角度是否有效；缺指针模型/执行失败时为 false，不能换算成 0 读数
};

// 推理返回值：状态 + 受影响类型掩码(bit n 对应标定 type n) + 有效识别框。
//   status != Success 且 failedTypeMask == 0 表示整帧都不可用（如解码失败）；
//   PartialFailure 时只跳过 failedTypeMask 覆盖的业务点，其余点继续判定。
struct InferenceResult {
    InferenceStatus status = InferenceStatus::Success;
    unsigned failedTypeMask = 0;
    std::vector<YyRecognition> recs;
};

// —— 判定结果 ——
struct YyJudgeResult {
    bool        matched = false;    // 是否成功得出读数/状态（type4/5 恒为 true，检测到与否体现在文案）
    bool        detected = false;   // 是否真的命中了识别框（未检出/未匹配 = false）
    float       confidence = 0.f;   // 置信度 [0,1]: 命中识别框的 score；未检出/未匹配 = 0
    std::string alarmType;          // 永耀 alarm_type：MeterPointerValue 等
    std::string alarmValue;         // 读数/状态（如 "开关关" / "指针值: 150.00"）
    std::string alarmDesc;          // 描述文案
    // 命中框（当前帧像素坐标，即已减 offset 的框再回加上去前的原始识别框），供报告配图画框。
    bool  hasBox = false;
    float bx1 = 0, by1 = 0, bx2 = 0, by2 = 0;
};

class InspectionJudge {
public:
    static constexpr float kMaxMatchDist = 60.f;   // 最近距离匹配阈值（像素），同 Python 版

    // 单预置位判定：对 recognitions 做偏移对齐 + 类型分支判定
    YyJudgeResult judge(const std::vector<YyRecognition>& recognitions,
                        const YyCalibration& cal,
                        float offsetX, float offsetY) const;

    // 类别/角度 → 中文读数（Python convert_read_result 全量移植）
    static std::string convertReadResult(const std::string& tag, float angle, float range);
    // 描述文案：replaceText 替换表优先，否则回落到 convertReadResult
    static std::string convertReadResultDesc(const std::string& tag, float angle, float range,
                                             const std::string& replaceText);
    // 标定类型 → 永耀 alarm_type
    static const char* alarmTypeOf(int type);

    // —— 新协议: 平台用 algo 名选算法, 不传 busId ——
    //   algo 名(小写) → 标定 type 位掩码(bit n 对应 type n)。返回 0 表示不认识。
    //   "snapshot" → kAlgoSnapshot(只截图上抛, 不判标定点); "all" → kAlgoAll(不过滤)。
    //   别名(旧拼音写法)在同一张表里。
    static constexpr unsigned kAlgoAll      = 0xFFFFFFFFu;
    // 截图位: type 只用到 1..9, 取高位不冲突。带这一位的 route 不查标定表,
    //   直接为该预置位产出一个"截图点"(InspectionPoint::snapshotOnly), 抓完图即上报。
    static constexpr unsigned kAlgoSnapshot = 1u << 30;
    static unsigned algoTypeMask(const std::string& algo);
    // 标定 type -> 平台 algo 名（replay/测试构造归一任务用）；未知 type 返回空串。
    static std::string algoNameOfType(int type);
    // 位掩码 → 可读名字，仅用于日志
    static std::string maskToString(unsigned mask);

private:
    static float centerDist(float sx1, float sy1, float sx2, float sy2,
                            float tx1, float ty1, float tx2, float ty2);
};

// —— 归一报告组装（snake_case，字段同 Python assemble_report；failure 时 value/desc 留空）——
//   imageB64 为整帧标注图的 JPEG base64（Python compress_frame(boxed_img) 同口径）；
//   传空表示本环境没有出图能力，回落占位串 PHOTO_BASE64_SLICE。
JsonPtr assembleYyReport(const std::string& taskName,
                         const std::string& cameraSipId,
                         const std::string& cameraChannel,
                         const std::string& presetName, int presetId, int presetBusId,
                         int calType, int success, int total,
                         const YyJudgeResult& r,
                         std::int64_t tsMs,
                         const std::string& imageB64 = std::string());

// —— 推理接口：仿真用 MockInspector，真机接 DetectUnit/RKNN ——
// 坐标约定：识别框为"标准图"像素坐标；调用方按抓图元数据里的云台回差 offset 平移后交判定器。
class IInspector {
public:
    virtual ~IInspector() = default;
    // 返回状态 + 识别结果；推理失败不能伪装成“空识别结果=正常未检出”。
    virtual InferenceResult recognize(int channel, int presetSn, const FrameHandle&,
                                      FrameBlockPool&) = 0;
    // 本实现具备的标定类型能力位(bit n = 标定 type n)；route 展开前用于过滤无能力点。
    virtual unsigned supportedTypeMask() const = 0;
    // 可选：把本实现内部的细分阶段耗时并入调用单元([infer])的观测快照。
    //   默认无细分(Mock/轻量实现)；真机 RknnInspector 覆盖为 decode/preprocess/meter/pointer/box/glass/postprocess。
    virtual void fillStageMetrics(std::vector<StageMetrics>& out) const { (void)out; }
};

// 仿真推理：按预置位查场景表（标准图坐标），无场景返回空(正常未检出)
class MockInspector final : public IInspector {
public:
    void setScene(int presetSn, const std::vector<YyRecognition>& recs) { scenes_[presetSn] = recs; }
    // 故障注入：让某预置位返回失败状态（failedTypeMask=0 表示整帧不可用）。
    void setStatus(int presetSn, InferenceStatus st, unsigned failedTypeMask = 0) {
        failureStatus_[presetSn] = st;
        failureTypes_[presetSn]  = failedTypeMask;
    }
    void clearStatus(int presetSn) {
        failureStatus_.erase(presetSn);
        failureTypes_.erase(presetSn);
    }
    InferenceResult recognize(int channel, int presetSn, const FrameHandle&,
                              FrameBlockPool&) override {
        (void)channel;
        InferenceResult res;
        auto fit = failureStatus_.find(presetSn);
        if (fit != failureStatus_.end()) {
            res.status = fit->second;
            res.failedTypeMask = failureTypes_[presetSn];
            return res;
        }
        auto it = scenes_.find(presetSn);
        if (it != scenes_.end()) res.recs = it->second;
        return res;
    }
    unsigned supportedTypeMask() const override {
        return 0x3FEu;   // 标定 type 1..9（Mock 不做模型能力裁剪）
    }
private:
    std::unordered_map<int, std::vector<YyRecognition>> scenes_;
    std::unordered_map<int, InferenceStatus> failureStatus_;
    std::unordered_map<int, unsigned> failureTypes_;
};

} // namespace iotbox

#endif // IOTBOX_INSPECTION_JUDGE_H
