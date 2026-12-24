// inspection_orchestrator.cpp — L2 上层：巡检编排者的装配、事件入口与批量收口
//
// 这一层只做三件事：
//   1) 装配期接线（设备/总线/控制/采图与推理单元/标定/通道映射）
//   2) handleNow 按 topic 分派到 route(计划) 或 events(结果)
//   3) markDone / abortRoutes：一条 route 的 judged+skipped 到齐后收口，全部到齐则整单 DONE
// 具体"归一 JSON -> 强类型批次 -> ChannelRoute"在 inspection_route.cpp，"结果 -> 判定 -> 上报"在 inspection_events.cpp。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"

namespace iotbox {

// ==================================================================
//  InspectionOrchestrator(编排者)
// ==================================================================
void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    TypedUnitBase<OrchMessage>::init(rt);     // 建本单元强类型输入队列
    if (input_) {
        // 背压丢弃: 采图/识别回流都可能带帧句柄, 丢消息必须把帧还回池
        input_->setDiscardHook([this](OrchMessage& m) {
            FrameHandle h;
            if (auto* ev = std::get_if<RecognizedEvent>(&m)) h = ev->frame;
            else if (auto* cv = std::get_if<CapturedEvent>(&m)) h = cv->frame;
            if (h && framePool_) framePool_->release(h);
        });
    }
}
void InspectionOrchestrator::attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                                    DeviceControlService* control) {
    rt_ = &rt; devices_ = dev; bus_ = bus; control_ = control;
}

// 总线订阅适配：Message(归一 topic + JSON) -> CommandMsg 入强类型队列。
void InspectionOrchestrator::submit(const Message& m) {
    CommandMsg c;
    c.topic = m.payload.topic;
    c.json  = m.payload.json;
    if (post(OrchMessage(std::move(c))) != 0) {
        logx::warn("orchestrator", "command dropped: input queue rejected (topic=%s)",
                   m.payload.topic.c_str());
    }
}

void InspectionOrchestrator::handleNow(OrchMessage& m) {
    if (auto* c = std::get_if<CommandMsg>(&m)) {
        if (!c->json) return;
        if (c->topic == topics::kCmdInspection) {
            // 载荷带 tasks[] = YongYaoCodec 归一任务；结构校验不过视为无效命令，直接忽略。
            InspectionBatch batch;
            if (parseInspectionBatch(*c->json, batch)) beginBatch(batch);
        } else if (c->topic == topics::kCmdSnapshot) {
            // 图片采集: 与巡检并列的另一条线, 只转台抓图上传(忙时由 beginSnapshotBatch 丢弃)
            SnapshotBatch batch;
            if (parseSnapshotBatch(*c->json, batch)) beginSnapshotBatch(batch);
        } else if (c->topic == topics::kCmdInspectionStop) {
            requestStop();                     // 停止: 推进到下一步时中止(不阻塞等待)
        }
    } else if (auto* ev = std::get_if<CapturedEvent>(&m)) {
        onCaptured(*ev);                       // 采集单元回流: 帧 -> 投推理 / 失败跳过
    } else if (auto* ev = std::get_if<RecognizedEvent>(&m)) {
        onRecognized(*ev);                     // 推理单元回流: 判定 -> 上报 -> 计数
    }
}

void InspectionOrchestrator::attachInspectionUnits(YyCaptureUnit* cap, YyInferUnit* inf) {
    std::vector<YyCaptureUnit*> one{cap};
    attachInspectionUnits(one, inf);
}
void InspectionOrchestrator::attachInspectionUnits(const std::vector<YyCaptureUnit*>& caps, YyInferUnit* inf) {
    std::map<int, YyCaptureUnit*> byChannel;
    for (std::size_t i = 0; i < caps.size(); ++i)
        byChannel[static_cast<int>(i) + 1] = caps[i];   // 兼容旧约定: 数组第 i 项服务本地通道 i+1
    attachInspectionUnits(byChannel, inf);
}
void InspectionOrchestrator::attachInspectionUnits(const std::map<int, YyCaptureUnit*>& caps, YyInferUnit* inf) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    captureUnits_ = caps;
    inferUnit_ = inf;
    framePool_ = inf ? inf->pool() : nullptr;   // 陈旧帧释放用(与单元同一池)
}

void InspectionOrchestrator::setCalibration(int channel, int busId, const YyCalibration& cal) {
    YyCalibration c = cal;
    if (c.busId    == 0) c.busId    = busId;
    if (c.presetSn == 0) c.presetSn = busId;      // 标定未写设备侧号时按业务号兜底
    c.localChannel = channel;                     // 新协议按"预置位+算法"展开点表时要按通道过滤
    calibrations_[std::to_string(channel) + ":" + std::to_string(busId)] = c;
}

void InspectionOrchestrator::setChannelMap(const std::string& businessChannel, int localChannel) {
    channelMap_[businessChannel] = localChannel;
}

void InspectionOrchestrator::markDone(const std::string& routeId) {
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!st || st->done) return;
    if (st->judged + st->skipped < st->route.pointTotal) return;
    st->done = true;
    logx::info("orchestrator", "route %s done: judged %zu, skipped %zu, total %zu",
               routeId.c_str(), st->judged, st->skipped, st->route.pointTotal);
    for (const auto& s : routes_) if (!s.done) return;   // 还有通道没跑完
    running_ = false;
    phase_ = InspPhase::DONE;
    logx::info("orchestrator", "command %s finished", batchId_.c_str());
}

void InspectionOrchestrator::abortRoutes() {
    // 停止/换任务: 代数 +1, 采图单元在 waypoint 边界退出, 队列里更老的 Route 直接作废
    ++epoch_;
    for (auto& kv : captureUnits_) if (kv.second) { kv.second->requestAbort(); kv.second->setEpoch(epoch_); }
    std::size_t remaining = 0;
    for (const auto& s : routes_) {
        const std::size_t left = s.route.pointTotal - s.judged - s.skipped;
        remaining += left;
    }
    abortedCount_ += remaining;
    routes_.clear();
    running_ = false;
    phase_ = InspPhase::DONE;
}

void InspectionOrchestrator::requestStop() {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    abortRoutes();
}

} // namespace iotbox
