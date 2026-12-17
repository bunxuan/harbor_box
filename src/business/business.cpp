// business.cpp — L2 业务层共用实现：句柄/检测结果与 Message 的互转、设备控制
//
// 巡检编排者与它的执行单元已拆到 inspection/ 下：
//   inspection_orchestrator.cpp  装配 / handleNow 分派 / markDone / abortRoutes
//   inspection_route.cpp         归一 JSON -> 强类型批次 -> ChannelRoute 计划
//   inspection_events.cpp        采图与识别回流 -> 判定 -> 上报
//   inspection_units.cpp         PresetCapturer / YyCaptureUnit / YyInferUnit
// 本文件只留与"哪个业务"无关的 L2 通用件。
#include "iotbox/business/business.h"
#include "iotbox/core/logx.h"

#include <cstring>

namespace iotbox {

// ==================================================================
//  句柄 / 检测结果 与 Message 的互转(只搬 8 字节句柄或几个标量, 从不搬大帧)
// ==================================================================
void packHandle(Message& m, const FrameHandle& h) {
    m.payload.bytes.resize(8);
    std::memcpy(m.payload.bytes.data(),     &h.index, 4);   // 前 4 字节: 槽下标
    std::memcpy(m.payload.bytes.data() + 4, &h.epoch, 4);   // 后 4 字节: 代数
}
FrameHandle unpackHandle(const Message& m) {
    FrameHandle h;                                          // 默认 {0,0}=空句柄
    if (m.payload.bytes.size() >= 8) {
        std::memcpy(&h.index, m.payload.bytes.data(),     4);
        std::memcpy(&h.epoch, m.payload.bytes.data() + 4, 4);
    }
    return h;
}
static JsonPtr detectionToJson(DeviceId dev, const Detection& d) {
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["label"]  = Json(d.label);
    j["score"]  = Json(static_cast<double>(d.score));
    j["x"] = Json(d.x); j["y"] = Json(d.y); j["w"] = Json(d.w); j["h"] = Json(d.h);
    return makeJson(std::move(j));
}
void packDetection(Message& m, DeviceId dev, const Detection& d) {
    m.type = MsgType::EVENT;
    m.payload.json = detectionToJson(dev, d);
}
Detection unpackDetection(const Message& m) {
    Detection d;
    if (m.payload.json) {
        const Json& j = *m.payload.json;
        d.device = static_cast<DeviceId>(j["device"].asInt(0));
        d.label  = j["label"].asString("");
        d.score  = static_cast<float>(j["score"].asNumber(0));
        d.x = static_cast<float>(j["x"].asNumber(0)); d.y = static_cast<float>(j["y"].asNumber(0));
        d.w = static_cast<float>(j["w"].asNumber(0)); d.h = static_cast<float>(j["h"].asNumber(0));
    }
    return d;
}

// ==================================================================
//  DeviceControlService(读传感器 / 串行化控制下发)
// ==================================================================
void DeviceControlService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
int DeviceControlService::readSensor(DeviceId id, MetricsSnapshot& out) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    out = d->status().metrics;                   // 走无锁快照, 不阻塞设备采集线程
    return 0;
}
int DeviceControlService::control(DeviceId id, const std::string& action,
                                  double pan, double tilt, double zoom) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    // demo 采用同步直通以保证巡检步骤顺序; 生产可改 post() 进 commandQueue_ 串行下发。
    Command cmd; cmd.type = MsgType::COMMAND; cmd.payload.topic = "cmd/device";
    Json a = Json::object();
    a["action"] = Json(action); a["pan"] = Json(pan); a["tilt"] = Json(tilt); a["zoom"] = Json(zoom);
    return d->control(cmd, makeJson(std::move(a)));
}
int DeviceControlService::control(DeviceId id, const std::string& action, JsonPtr args) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    Command cmd; cmd.type = MsgType::COMMAND; cmd.payload.topic = "cmd/device";
    if (args && (*args)["action"].asString("").empty()) {
        Json copy = *args;
        copy["action"] = Json(action);
        return d->control(cmd, makeJson(std::move(copy)));
    }
    return d->control(cmd, args);
}
void DeviceControlService::handleNow(Task& t) {
    // 若走队列化控制路径(生产), 控制指令在此消费并串行执行
    (void)t;
}

} // namespace iotbox
