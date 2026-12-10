// yongyao_codec.h — 永耀智能巡检平台协议编解码器（harbor_box 适配 · M1 协议接入）
//
// 协议依据：py/yongyao-ptz-capture/docs/永耀项目协议与接口清单.md
//           + 真实下发命令样例（永耀下发命令(1).json, task 54）
//
// ── 下行（永耀 → 盒子，MQTT /mengbian/intelligent/<sip>）────────────────────
//   payload = 一份完整 JSON 文档（MQTT 自带消息边界，无需行分帧）：
//     {
//       "event": "/polling_task_config",     // 事件类型
//       "message_id": "...",
//       "task_config": [                      // 按设备拆分的任务列表
//         { "task_name": 54,
//           "alarm_upload": "https://.../inspectionTour",   // 结果回传地址
//           "camera_sip_id": "05741107011115434101",
//           "camera_channel": "34020000001320000001",
//           "preset_algo": [ { "preset_name":"预置位2", "preset_id":2, "preset_bus_id":2 }, ... ]
//         }, ... ]
//     }
//   归一映射（永耀蛇形 → 框架统一 Message）：
//     /polling_task_config -> payload.topic = "cmd/inspection",  MsgType::COMMAND
//     /polling_task_stop   -> payload.topic = "cmd/inspection-stop", MsgType::COMMAND
//     其他               -> payload.topic = "evt/yongyao", MsgType::EVENT（透传给 L2 观察）
//   归一后的 payload.json（L2 只认这个形状，不再感知永耀原始字段）：
//     { "event", "message_id", "task_count",
//       "tasks": [ { "taskName", "alarmUpload", "cameraSipId", "cameraChannel",
//                    "presetCount", "presets": [ {"presetId","presetBusId","presetName"} ] } ] }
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
// 分帧策略：feed() 攒包 + decode() 按"字符串转义感知的大括号配平"提取完整 JSON 对象，
//   一次 feed 可解出多条命令，天然容忍 TCP 粘包/半包；MQTT 单条 pub 天然完整，本实现更稳。
#ifndef IOTBOX_YONGYAO_CODEC_H
#define IOTBOX_YONGYAO_CODEC_H

#include <string>

#include "iotbox/core/topics.h"
#include "iotbox/presentation/presentation.h"

namespace iotbox {

class YongYaoCodec final : public IProtocolCodec {
public:
    explicit YongYaoCodec(ProtocolId p = ProtocolId::MQTT) : proto_(p) {}
    ProtocolId protocol() const override { return proto_; }
    int  feed(const ByteBuffer& chunk) override;
    bool decode(Message& out) override;
    bool encode(const Message& m, ByteBuffer& out) override;

    // 归一主题：值统一在 iotbox/core/topics.h，这里只是既有引用的别名
    // （新代码直接用 topics::kCmdInspection 等，不要再加第二份字面量）
    static constexpr const char* TOPIC_CMD_INSPECTION      = topics::kCmdInspection;
    static constexpr const char* TOPIC_CMD_INSPECTION_STOP = topics::kCmdInspectionStop;
    static constexpr const char* TOPIC_EVT_YONGYAO         = topics::kEvtYongyao;
    static constexpr const char* TOPIC_EVT_REPORT          = topics::kEvtInspectionReport;
private:
    ProtocolId  proto_;
    std::string buf_;              // 粘包缓冲
    std::size_t overflowDropped_ = 0;    // 超限报文丢弃数
    std::size_t badFrameDropped_ = 0;    // 非法 JSON 帧丢弃数
    std::size_t rejectedTasks_   = 0;    // 缺 alarm_upload/camera_channel 被拒的子任务数
};

} // namespace iotbox

#endif // IOTBOX_YONGYAO_CODEC_H
