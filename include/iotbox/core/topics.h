// topics.h — 总线主题字面量的唯一出处
//
// 这些字符串是跨模块契约：发送方写进 Message.payload.topic，订阅方按同一字符串
// 挂到 MessageBus 上。字面量散在各文件里时，改一个话题名要同步 3~5 个地方，
// 漏一处就是"消息发出去没人收"——运行期静默失效，一条日志都不会打。
//
// 集中到这里之后：改话题名 = 改一行；拼错在编译期就能发现（constexpr 比较）。
//
// 命名约定：cmd/* 是命令（MsgType::COMMAND），evt/* 是事件（MsgType::EVENT）。
// 不在本表里的主题字面量只剩兜底值（presentation.cpp 的 "cmd/unknown"）。
#ifndef IOTBOX_CORE_TOPICS_H
#define IOTBOX_CORE_TOPICS_H

namespace iotbox {
namespace topics {

// ==================================================================
//  巡检：外部下发
// ==================================================================
// 平台 /polling_task_config 经 YongYaoCodec 归一后投这里，载荷带 tasks[]
constexpr const char* kCmdInspection     = "cmd/inspection";
// 平台 /polling_task_stop；直通置位，不排队
constexpr const char* kCmdInspectionStop = "cmd/inspection-stop";
// 平台 /snapshot_task_config：图片采集（不判定，只转台抓图 + 传到检测服务）。
//   与巡检完全分开的一条业务线：没有 algo、没有 alarm_upload，载荷带 uploadUrl。
constexpr const char* kCmdSnapshot       = "cmd/snapshot";
// 平台 /silent_task_config：静默检测采集。同样只抓图，但上传接口多一个 result_text。
constexpr const char* kCmdSilent         = "cmd/silent";

// ==================================================================
//  巡检：内部回流（编排者 <-> 单元）
// ==================================================================
// 编排者 -> 采图单元：一条 ChannelRoute 一次入队
constexpr const char* kCmdYyRun          = "cmd/yy-run";
// 采图 -> 推理：帧所有权随消息转移
constexpr const char* kCmdYyInfer        = "cmd/yy-infer";
// 采图单元回流：成功带 FrameHandle；失败表示该物理预置位整组跳过
constexpr const char* kEvtYyCaptured     = "evt/yy-captured";
// 推理单元回流：识别结果
constexpr const char* kEvtYyRecognized   = "evt/yy-recognized";
// 判定后的报告 -> 订阅方交给 L1 egress
constexpr const char* kEvtInspectionReport = "evt/inspection-report";

// ==================================================================
//  人员
// ==================================================================
// 一次 tick = 一次任务；队列深度 1 + DISCARD_OLDEST，只跑最新一拍
constexpr const char* kCmdPersonRun      = "cmd/person-run";

// ==================================================================
//  codec 透传
// ==================================================================
// 未知的永耀事件原样透传给 L2 观察，不做归一
constexpr const char* kEvtYongyao        = "evt/yongyao";

}  // namespace topics
}  // namespace iotbox

#endif  // IOTBOX_CORE_TOPICS_H
