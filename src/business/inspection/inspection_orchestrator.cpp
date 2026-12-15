// inspection_orchestrator.cpp — L2 上层：巡检编排者的装配、事件入口与批量收口
//
// 这一层只做三件事：
//   1) 装配期接线（设备/总线/控制/采图与推理单元/标定/通道映射）
//   2) handleNow 按 topic 分派到 route(计划) 或 events(结果)
//   3) markDone / abortRoutes：一条 route 的 judged+skipped 到齐后收口，全部到齐则整单 DONE
// 具体"JSON -> ChannelRoute"在 inspection_route.cpp，"结果 -> 判定 -> 上报"在 inspection_events.cpp。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"

namespace iotbox {

// ==================================================================
//  InspectionOrchestrator(编排者)
// ==================================================================
void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    WorkerUnitBase::init(rt);                 // 建本单元输入队列
    if (input_) {
        // 背压丢弃: evt/yy-recognized 带帧句柄(报告出图用), 丢消息必须把帧还回池
        input_->setDiscardHook([this](Task& t) {
            if (t.payload.topic == topics::kEvtYyRecognized) {
                const FrameHandle h = unpackHandle(t);
                if (h && framePool_) framePool_->release(h);
            }
        });
    }
}
void InspectionOrchestrator::attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                                    DeviceControlService* control) {
    rt_ = &rt; devices_ = dev; bus_ = bus; control_ = control;
}

void InspectionOrchestrator::handleNow(Task& t) {
    const std::string& topic = t.payload.topic;
    if (topic == topics::kCmdInspection) {
        // 载荷带 tasks[] = YongYaoCodec 归一任务；缺 tasks[] 视为无效命令，直接忽略。
        if (t.payload.json && (*t.payload.json)["tasks"].isArray()) {
            beginBatch(*t.payload.json);       // 折成 N 条 Route 并整条下发, 立即返回
        }
    } else if (topic == topics::kCmdInspectionStop) {
        requestStop();                         // 停止: 推进到下一步时中止(不阻塞等待)
    } else if (topic == topics::kCmdSnapshot) {
        // 图片采集: 与巡检并列的另一条线, 只转台抓图上传(忙时由 beginSnapshotBatch 丢弃)
        if (t.payload.json && (*t.payload.json)["tasks"].isArray()) {
            beginSnapshotBatch(*t.payload.json);
        }
    } else if (topic == topics::kCmdSilent) {
        // 静默检测: 同一条采集路径, 换成 /silent/upload(多一个 result_text)
        if (t.payload.json && (*t.payload.json)["tasks"].isArray()) {
            beginSilentBatch(*t.payload.json);
        }
    } else if (topic == topics::kEvtYyCaptured) {
        onCaptured(t);                         // 采集单元回流: 帧 -> 投推理 / 失败跳过
    } else if (topic == topics::kEvtYyRecognized) {
        onRecognized(t);                       // 推理单元回流: 判定 -> 上报 -> 推下一步
    }
}

void InspectionOrchestrator::attachInspectionUnits(YyCaptureUnit* cap, YyInferUnit* inf) {
    std::vector<YyCaptureUnit*> one{cap};
    attachInspectionUnits(one, inf);
}
void InspectionOrchestrator::attachInspectionUnits(const std::vector<YyCaptureUnit*>& caps, YyInferUnit* inf) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    captureUnits_.clear();
    for (std::size_t i = 0; i < caps.size(); ++i)
        captureUnits_[static_cast<int>(i) + 1] = caps[i];   // 约定: 第 i 个单元服务本地通道 i+1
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
