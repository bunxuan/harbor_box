// inspection_flow.h — 检查业务的强类型契约：业务输入模型 + 单元间消息
//
// 分三层：
//   1) 业务输入(Batch 模型)：parseInspectionBatch/parseSnapshotBatch 把"归一 JSON"校验后转成它，
//      beginBatch()/beginSnapshotBatch() 只认这些结构，不再碰 Json 字段名；
//   2) 采集/推理的内部消息(RunRequest / CapturedEvent / InferRequest / RecognizedEvent)：
//      编排者 <-> 采图 / 推理 单元之间走强类型队列(TypedUnitBase)，不再用 JSON + 话题字符串；
//   3) 编排者收件箱 OrchMessage：总线命令(仍是归一 JSON) 与 单元回流事件 的 variant。
// 说明：Batch 模型只描述"平台下发了什么"；"哪些标定点要判"仍由编排者结合标定表展开。
#ifndef IOTBOX_INSPECTION_FLOW_H
#define IOTBOX_INSPECTION_FLOW_H

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include "iotbox/core/json.h"
#include "iotbox/driver/driver.h"              // FrameHandle
#include "iotbox/business/inspection_judge.h"  // YyRecognition

namespace iotbox {

// ==================================================================
//  1) 业务输入模型（协议归一 JSON -> 强类型；纯结构，不含标定展开）
// ==================================================================
struct PresetRef {
    int         presetSn = 0;        // 设备侧预置位号（转台用）
    std::string presetName;
};

// 一条永耀巡检任务（= 一条 camera_channel 的 task_config）
struct InspectionTaskSpec {
    std::string taskName;
    std::string cameraSipId;
    std::string cameraChannel;       // 业务通道号（需在 camera.json 映射表里）
    std::string alarmUpload;         // 永耀报告出口
    unsigned    algoMask = 0;        // task 级 algo 串 -> 标定 type 位掩码
    std::vector<PresetRef> presets;
};
struct InspectionBatch {
    std::string batchId;             // message_id
    std::vector<InspectionTaskSpec> tasks;
};

// 一份图片采集命令（/snapshot_task_config）。
//   不再携带点位表：kCmdSnapshot 固定拍"全部摄像头 × 各自全部预置位"（见 beginSnapshotBatch），
//   命令里只保留批次号与可选出口地址/任务名。
struct SnapshotBatch {
    std::string batchId;
    std::string taskName;
    std::string uploadUrl;           // 空 = 回落 config 的 snapshot_upload_url
};

// ==================================================================
//  2) 路线/采集/推理的强类型结构
// ==================================================================
// 一个物理预置位下的业务点（判定点或截图点）
struct InspectionPoint {
    int         busId = 0;           // 业务侧ID(标定表 key / 上报归账)
    std::string name;                // 业务点名(报告用)
    bool        snapshotOnly = false;// true = 截图点: 不查标定、不推理, 抓完图即上报
};

// 编排者展开后的一个物理预置位（一次 goto/抓图/ECC/推理）
struct InspectionPreset {
    int         presetSn = 0;
    std::string standardImg;         // 标准图路径/标签(offset 用)
    std::vector<InspectionPoint> points;
};

// 编排者 -> 采图单元：一条路线一次入队，采图单元按 presets 顺序逐物理位执行
struct RunRequest {
    std::uint32_t epoch = 0;         // 任务代数: 采图单元据此丢弃队列里的旧路线
    std::string routeId;
    int         channel = 0;         // 本地通道号
    std::vector<InspectionPreset> presets;
};

// 采图单元 -> 编排者：一个物理位的抓拍结果（ok=false 时 frame 无效，整组点跳过）
struct CapturedEvent {
    std::string routeId;
    int         channel = 0;
    int         presetSn = 0;
    bool        ok = false;
    int         attempts = 0;
    double      clarity = 0.0;
    float       dx = 0.f, dy = 0.f;
    FrameLease  frame;               // 成功帧所有权（RAII 随事件转移；失败时为空）
};

// 编排者 -> 推理单元：一次识别请求（帧所有权随请求转移）
struct InferRequest {
    std::string routeId;
    int         channel = 0;
    int         presetSn = 0;
    float       dx = 0.f, dy = 0.f;
    FrameLease  frame;
};

// 推理单元 -> 编排者：一次识别结果（帧所有权转回编排者，判定后交给 ReportUnit）
struct RecognizedEvent {
    std::string routeId;
    int         channel = 0;
    int         presetSn = 0;
    float       dx = 0.f, dy = 0.f;
    FrameLease  frame;
    InferenceStatus status = InferenceStatus::Success;
    unsigned    failedTypeMask = 0;  // bit n = 标定 type n；status!=Success 且为 0 表示整帧不可用
    std::vector<YyRecognition> recs;
};

// ==================================================================
//  3) 编排者收件箱：总线命令(归一 JSON) 或 单元回流事件
// ==================================================================
struct CommandMsg {
    std::string topic;
    JsonPtr     json;
    // 提交顺序号: 供 requestStop 做“停止屏障”，拒绝已入队但尚未执行的旧开始命令。
    std::uint64_t submitSeq = 0;
};
using OrchMessage = std::variant<CommandMsg, CapturedEvent, RecognizedEvent>;

} // namespace iotbox

#endif // IOTBOX_INSPECTION_FLOW_H