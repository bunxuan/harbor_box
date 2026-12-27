// yongyao_codec.h — 永耀智能巡检平台协议编解码器（现行新协议 · 2026-12 现场格式）
//
// ── 下行（永耀 → 盒子，MQTT /mengbian/intelligent/<camera_sip_id>）────────────
//   payload = 一份完整 JSON 文档（MQTT 自带消息边界，无需行分帧）。
//
//   ① 巡检任务 /polling_task_config（会判定、会发报告）：
//     {
//       "event": "/polling_task_config",
//       "message_id": 4230,
//       "task_config": [                       // 同一通道可下发多条任务(不同 algo)
//         { "task_name": 12483,
//           "alarm_upload": "http://.../inspectionTour",   // 结果回传地址
//           "camera_sip_id": "35020000001320000001",
//           "camera_channel": "34020000001320000001",
//           "algo": "bmwh,jsxs",                            // 逗号串, 大小写不敏感
//           "preset_algo": [ { "preset_name":"预置点 1", "preset_id":1, "preset_bus_id":null } ]
//         } ]
//     }
//
//   ② 图片采集 /snapshot_task_config（不判定、只抓图上传）：
//     {
//       "event": "/snapshot_task_config",
//       "message_id": 4301,
//       "task_config": [
//         { "task_name": 12483,
//           "camera_sip_id": "35020000001320000001",
//           "camera_channel": "34020000001320000001",
//           "upload_url": "http://192.168.31.112:8080/api/detection/inspection/upload",
//           "preset_list": [ { "preset_name":"预置点 1", "preset_id":1 } ]   // 无 algo/busId
//         } ]
//     }
//
//   关键约定：点表不在报文里。转台只看 preset_id（设备预置位号），
//   该位下要判哪些点由 route 按 "presetId + algo" 从标定展开（见 inspection_route.cpp）。
//   采集任务(/snapshot_task_config)固定拍"全部摄像头 × 各自全部预置位"（预置位取标定表），
//   报文里的 camera_channel / preset_list 不再参与执行，upload_url 仍优先于 config 默认出口。
//
//   归一映射（永耀蛇形 → 框架统一 Message）：
//     /polling_task_config  -> payload.topic = "cmd/inspection",  MsgType::COMMAND
//     /polling_task_stop    -> payload.topic = "cmd/inspection-stop", MsgType::COMMAND
//     /snapshot_task_config -> payload.topic = "cmd/snapshot",    MsgType::COMMAND
//     其他                  -> payload.topic = "evt/yongyao", MsgType::EVENT（透传给 L2 观察）
//   归一后的 payload.json（L2 只认这个形状，不再感知永耀原始字段）：
//     { "event", "message_id", "task_count",
//       "tasks": [ { "taskName", "alarmUpload", "cameraSipId", "cameraChannel",
//                    "algos": ["bmwh","jsxs"],
//                    "presetCount", "presets": [ {"presetId","presetBusId","presetName"} ] } ] }
//   algo 归一规则：逗号/分号串或数组都能吃，去空白转小写；null/缺失 -> 空数组。
//   preset_bus_id 是历史字段，新协议恒为 null，归一成空串保留原样，不再参与选点。
//
// ── 上行（盒子 → 永耀，POST {alarm_upload}，token 头）────────────────────────
//   权威依据 = 现役生产版 C:\JyB\pwo\inspection\smart_inspect_new.py 的 assemble_report
//   （在生产环境与真实 alarm_upload 接口跑通），格式为 snake_case：
//     { "task_name", "camera_sip_id", "camera_channel",
//       "current_preset": {"preset_bus_id","preset_id","preset_name"},
//       "event_type", "preset_task_success", "preset_task_failed", "preset_total",
//       "message",
//       "result": [ { "alarm_time_stamp", "image",
//                     "alarm_item": [ {"alarm_type","alarm_value","alarm_desc"} ] } ] }
//   encode() 对该形状原样透传（assembleYyReport 产出的即此形状，与现役实现字节级一致）。
//   注意：harbor_box/py/ 下其他工程的协议文档与本产品无关，不作为本协议依据。
//
// 分帧策略：MQTT 单条 pub 天然完整；保留 feed() 缓冲是为兼容离线注入/分段测试和后续可能的
//   流式传输（按转义感知的大括号配平提取完整 JSON 对象）。当前 L1 只有 MQTT 一条真实入站。
#ifndef IOTBOX_YONGYAO_CODEC_H
#define IOTBOX_YONGYAO_CODEC_H

#include <cstddef>
#include <string>

#include "iotbox/core/common.h"
#include "iotbox/core/topics.h"

namespace iotbox {

class YongYaoCodec {
public:
    // 归一主题：值统一在 iotbox/core/topics.h，这里只是既有引用的别名
    // （新代码直接用 topics::kCmdInspection 等，不要再加第二份字面量）
    static constexpr const char* TOPIC_CMD_INSPECTION      = topics::kCmdInspection;
    static constexpr const char* TOPIC_CMD_INSPECTION_STOP = topics::kCmdInspectionStop;
    static constexpr const char* TOPIC_CMD_SNAPSHOT        = topics::kCmdSnapshot;
    static constexpr const char* TOPIC_EVT_YONGYAO         = topics::kEvtYongyao;
    static constexpr const char* TOPIC_EVT_REPORT          = topics::kEvtInspectionReport;

    explicit YongYaoCodec(ProtocolId p = ProtocolId::MQTT) : proto_(p) {}
    ProtocolId protocol() const { return proto_; }
    int  feed(const ByteBuffer& chunk);                     // 投喂字节/完整 payload, 返回消费字节数
    bool decode(Message& out);                              // 缓冲内若有完整帧 -> 归一消息
    bool encode(const Message& m, ByteBuffer& out);         // 消息 -> 待发送字节

private:
    // task_config[] -> tasks[] 的归一（只在这里认识永耀的蛇形字段名）
    Json normalizeTasks(Json& taskConfig);
    // 采集任务：字段更少，也不拼 algos、不认 busId
    Json normalizeSnapshotTasks(Json& taskConfig);

    ProtocolId  proto_;
    std::string buf_;              // 粘包/分段缓冲
    std::size_t overflowDropped_ = 0;    // 超限报文丢弃数
    std::size_t badFrameDropped_ = 0;    // 非法 JSON 帧丢弃数
    std::size_t rejectedTasks_   = 0;    // 缺 alarm_upload/camera_channel 被拒的子任务数
};

} // namespace iotbox

#endif // IOTBOX_YONGYAO_CODEC_H