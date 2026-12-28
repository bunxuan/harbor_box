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

#include <algorithm>
#include <chrono>

namespace iotbox {

// ==================================================================
//  InspectionOrchestrator(编排者)
// ==================================================================
InspectionOrchestrator::InspectionOrchestrator() = default;
InspectionOrchestrator::~InspectionOrchestrator() {
    stop();                                  // 先停本单元线程再析构成员；报告/上传线程由装配根按序停
}

UnitMetrics InspectionOrchestrator::metrics() const {
    UnitMetrics m = TypedUnitBase<OrchMessage>::metrics();
    stages_.fill(m.stages);
    return m;
}

void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    TypedUnitBase<OrchMessage>::init(rt);     // 建本单元强类型输入队列
    if (input_) {
        // 背压丢弃: 采图/识别回流都可能带帧所有权; 丢消息由事件内 FrameLease 自动还池，
        //   并把对应预置位计入 skipped，避免 route 永远等不齐 judged+skipped。
        input_->setDiscardHook([this](OrchMessage& m) {
            if (auto* recEv = std::get_if<RecognizedEvent>(&m)) {
                const std::string routeId = recEv->routeId;
                const int sn = recEv->presetSn;
                recEv->frame.reset();
                onRecognizedDropped(routeId, sn);
            } else if (auto* capEv = std::get_if<CapturedEvent>(&m)) {
                const std::string routeId = capEv->routeId;
                const int sn = capEv->presetSn;
                capEv->frame.reset();
                onCapturedDropped(routeId, sn);
            }
        });
    }
}

void InspectionOrchestrator::start() {
    TypedUnitBase<OrchMessage>::start();
}

void InspectionOrchestrator::stop() {
    requestStop();
    TypedUnitBase<OrchMessage>::stop();
    drainInputQueue();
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
    c.submitSeq = submitSeq_.fetch_add(1, std::memory_order_relaxed) + 1;
    if (post(OrchMessage(std::move(c))) != 0) {
        logx::warn("orchestrator", "command dropped: input queue rejected (topic=%s)",
                   m.payload.topic.c_str());
    }
}

void InspectionOrchestrator::handleNow(OrchMessage& m) {
    if (auto* c = std::get_if<CommandMsg>(&m)) {
        if (c->topic == topics::kCmdInspectionStop) {
            // 停止命令：既取消当前路线，也把“之前已入队但还没处理”的开始命令一起作废。
            requestStopUpTo(c->submitSeq != 0 ? c->submitSeq : submitSeq_.load());
            return;
        }
        if (!c->json) return;
        // 停止屏障：先投递 start、紧接着 requestStop 时，stop 可能直接执行而 start 仍在队列里。
        if (c->submitSeq != 0 && c->submitSeq <= stopBarrier_.load()) {
            logx::warn("orchestrator", "stale command ignored after stop (seq=%llu, barrier=%llu, topic=%s)",
                       static_cast<unsigned long long>(c->submitSeq),
                       static_cast<unsigned long long>(stopBarrier_.load()),
                       c->topic.c_str());
            return;
        }
        if (c->topic == topics::kCmdInspection) {
            // 载荷带 tasks[] = YongYaoCodec 归一任务；结构校验不过视为无效命令，直接忽略。
            InspectionBatch batch;
            if (parseInspectionBatch(*c->json, batch)) beginBatch(batch);
        } else if (c->topic == topics::kCmdSnapshot) {
            // 图片采集: 与巡检并列的另一条线, 只转台抓图上传(忙时由 beginSnapshotBatch 丢弃)
            SnapshotBatch batch;
            if (parseSnapshotBatch(*c->json, batch)) beginSnapshotBatch(batch);
        }
    } else if (auto* ev = std::get_if<CapturedEvent>(&m)) {
        onCaptured(*ev);                       // 采集单元回流: 帧 -> 投推理 / 失败跳过
    } else if (auto* recEv = std::get_if<RecognizedEvent>(&m)) {
        onRecognized(*recEv);                  // 推理单元回流: 判定 -> 上报 -> 计数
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

InspectionProgress InspectionOrchestrator::progress() const {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    InspectionProgress p;
    p.phase = phase_;
    for (const auto& s : routes_) {
        p.total   += s.route.pointTotal;
        p.judged  += s.judged;
        p.skipped += s.skipped;
    }
    p.processed = processedCount_;
    p.reports   = reportCount_;
    p.aborted   = abortedCount_;
    return p;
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
    // 停止/换任务: 代数 +1, 采图单元在 waypoint/驻留切片边界退出, 队列里更老的 Route 直接作废。
    //   不使用独立的 abort 标志，避免“检查后清零”覆盖停止信号。
    ++epoch_;
    for (auto& kv : captureUnits_) if (kv.second) kv.second->setEpoch(epoch_);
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

void InspectionOrchestrator::requestStopUpTo(std::uint64_t seq) {
    std::uint64_t cur = stopBarrier_.load();
    while (cur < seq && !stopBarrier_.compare_exchange_weak(cur, seq)) {}
    std::lock_guard<std::recursive_mutex> g(mtx_);
    abortRoutes();
}

void InspectionOrchestrator::requestStop() {
    requestStopUpTo(submitSeq_.load());
}

void InspectionOrchestrator::skipPresetLocked(RouteContext* st, int presetSn, const char* reason) {
    if (!st) return;
    const InspectionPreset* grp = findPreset(st->route, presetSn);
    const std::size_t nPts = grp ? grp->points.size() : 0;
    logx::warn("orchestrator", "[preset %d] %s -> %zu point(s) skipped (route %s)",
               presetSn, reason, nPts, st->route.taskId.c_str());
    st->skipped += nPts;
    markDone(st->route.taskId);
}

void InspectionOrchestrator::onCapturedDropped(const std::string& routeId, int presetSn) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    if (!running_) return;
    for (auto& s : routes_) {
        if (s.route.taskId != routeId) continue;
        skipPresetLocked(&s, presetSn, "captured event dropped/rejected");
        return;
    }
}

void InspectionOrchestrator::onRecognizedDropped(const std::string& routeId, int presetSn) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    if (!running_) return;
    for (auto& s : routes_) {
        if (s.route.taskId != routeId) continue;
        skipPresetLocked(&s, presetSn, "recognized event dropped/rejected");
        return;
    }
}

void InspectionOrchestrator::onRouteDropped(const std::string& routeId) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    if (!running_) return;
    for (auto& s : routes_) {
        if (s.route.taskId != routeId) continue;
        const std::size_t used = s.judged + s.skipped;
        const std::size_t left = (s.route.pointTotal > used) ? (s.route.pointTotal - used) : 0;
        logx::warn("orchestrator", "route %s dropped from capture queue -> %zu point(s) skipped",
                   routeId.c_str(), left);
        s.skipped += left;
        abortedCount_ += left;
        markDone(routeId);
        return;
    }
}

void InspectionOrchestrator::drainInputQueue() {
    if (!input_) return;
    OrchMessage m;
    std::size_t n = 0;
    while (input_->waitPop(m, 0)) ++n;   // 事件内 FrameLease 随消息析构自动归还
    if (n) logx::warn("orchestrator", "drained %zu leftover message(s) at stop", n);
}

} // namespace iotbox