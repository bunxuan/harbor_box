// inspection_events.cpp — 编排者的"结果"侧：采图回流、识别回流、逐点判定与上报
//
// 两个入口都只处理"本路线还在不在"：
//   evt/yy-captured   采图成功 -> 投 cmd/yy-infer（帧所有权转移）；失败 -> 该物理位的点整组跳过
//   evt/yy-recognized 识别结果 -> 按 presetSn 取回本路线点表 -> 逐点 judge -> 组报告 -> L1 egress
// 作废规则：routeId 不在当前 routes_ 里（已停止/已换任务）即陈旧，有帧则归池，不判定不上报。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"

#include <chrono>
#include <string>
#include <vector>

namespace iotbox {

const InspectionOrchestrator::ChannelPreset*
InspectionOrchestrator::findPreset(const ChannelRoute& route, int presetSn) {
    for (const auto& g : route.presets) if (g.presetSn == presetSn) return &g;
    return nullptr;
}

void InspectionOrchestrator::onCaptured(Task& t) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    Json& p = *t.payload.json;
    const FrameHandle fh = unpackHandle(t);
    const std::string routeId = p.at("routeId").asString("");
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) {                            // 已停止/已换任务 -> 陈旧帧归池
        if (fh && framePool_) framePool_->release(fh);
        return;
    }

    const int sn = static_cast<int>(p.at("presetSn").asInt());
    const ChannelPreset* grp = findPreset(st->route, sn);
    if (!grp) {                                        // 不该发生: 路线正是按同一份 presets 建的
        logx::warn("", "[preset %d] captured group missing in route -> frame released", sn);
        if (fh && framePool_) framePool_->release(fh);
        return;
    }
    const std::size_t nPts = grp->points.size();

    // —— 采图失败(3 次仍糊/抓图错): 该物理位下的所有点一起跳过; 采图单元继续下一个 ——
    if (!p.at("ok").asBool(false)) {
        // 这里的编号是设备侧 presetSn(不是 busId), 前缀写清楚免得和 judged 行混
        logx::warn("", "[preset %d] capture abandoned (attempts=%d clarity=%.0f) -> %zu point(s) skipped",
                   sn, static_cast<int>(p.at("attempts").asInt()),
                   static_cast<double>(p.at("clarity").asNumber()), nPts);
        st->skipped += nPts;
        markDone(routeId);
        return;
    }

    // —— 有帧: 一次推理服务该物理位下的全部业务点(帧所有权随消息转移) ——
    Task q;
    q.type = MsgType::COMMAND;
    q.payload.topic = topics::kCmdYyInfer;
    Json ip = Json::object();
    ip["routeId"]  = Json(routeId);
    ip["presetSn"] = Json(static_cast<std::int64_t>(sn));
    ip["channel"]  = Json(static_cast<std::int64_t>(p.at("channel").asInt(st->route.localChannel)));
    ip["dx"]       = Json(static_cast<double>(p.at("dx").asNumber()));
    ip["dy"]       = Json(static_cast<double>(p.at("dy").asNumber()));
    // 不带 points: 点表由编排者自己保管(ChannelRoute.presets), 事件只负责"哪张图、偏多少"。
    q.payload.json = makeJson(std::move(ip));
    packHandle(q, fh);
    inferUnit_->post(q);
    phase_ = InspPhase::DETECTING;
}

void InspectionOrchestrator::onRecognized(Task& t) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    Json& p = *t.payload.json;
    const FrameHandle fh = unpackHandle(t);               // 报告配图用, 本函数出口统一归还
    auto releaseFrame = [&]() { if (fh && framePool_) framePool_->release(fh); };
    const std::string routeId = p.at("routeId").asString("");
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) { releaseFrame(); return; }     // 已停止/已换任务 -> 丢弃, 不上报

    const int sn = static_cast<int>(p.at("presetSn").asInt());
    const int ch = static_cast<int>(p.at("channel").asInt(st->route.localChannel));
    const double dx = p.at("dx").asNumber(), dy = p.at("dy").asNumber();

    // 点表不再随事件传: 从本路线自己的 presets 里按 presetSn 取回(与采图时同一份数据)。
    const ChannelPreset* grp = findPreset(st->route, sn);
    if (!grp) {                                            // 不该发生: 路线与 presets 同源
        logx::warn("", "[preset %d] recognized group missing in route -> frame released", sn);
        releaseFrame();
        return;
    }

    // 识别只跑了一次(整个物理预置位), 这里解析一次, 供该位下所有业务点复用。
    std::vector<YyRecognition> recs;
    Json& arr = p["recs"];
    for (std::size_t i = 0; i < arr.size(); ++i) {
        YyRecognition r;
        r.cls   = arr[i].at("cls").asString("");
        r.score = static_cast<float>(arr[i].at("score").asNumber());
        r.x1 = static_cast<float>(arr[i].at("x1").asNumber());
        r.y1 = static_cast<float>(arr[i].at("y1").asNumber());
        r.x2 = static_cast<float>(arr[i].at("x2").asNumber());
        r.y2 = static_cast<float>(arr[i].at("y2").asNumber());
        r.angle = static_cast<float>(arr[i].at("angle").asNumber());
        recs.push_back(r);
    }

    // —— 逐业务点判定 + 上报: 同一帧/同一 ECC 偏移, 各自查自己的标定框 ——
    const std::vector<ChannelPoint>& pts = grp->points;
    // 配图缓存: 未命中的点共用同一张"无框整帧", 只编一次 JPEG(命中点各自画框)
    std::string plainB64;
    bool plainDone = false;
    for (std::size_t k = 0; k < pts.size(); ++k) {
        const int bus = pts[k].busId;
        const std::string name = pts[k].name;   // beginBatch 已兜底成 "预置位<bus>"

        auto it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(bus));
        if (it == calibrations_.end()) it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(sn));
        if (it == calibrations_.end()) {
            logx::warn("", "[preset %d/bus %d] recognized but no calibration -> skipped", sn, bus);
            ++st->skipped;
            continue;
        }
        const YyJudgeResult r = judge_.judge(recs, it->second,
                                             static_cast<float>(dx), static_cast<float>(dy));

        // —— 报告配图(同 Python: 整帧标注图, 不是 ROI 切片) ——
        //   命中: 画命中框 + 判决文案; 未命中: 整帧原图(Python assemble_failure_report 同口径)
        std::string imgB64;
        if (imageEncoder_ && fh && framePool_) {
            if (r.hasBox) {
                imageEncoder_->encode(fh, *framePool_, true, r.bx1, r.by1, r.bx2, r.by2,
                                      r.alarmDesc, imgB64);
            } else {
                if (!plainDone) {
                    plainDone = true;
                    imageEncoder_->encode(fh, *framePool_, false, 0.f, 0.f, 0.f, 0.f,
                                          std::string(), plainB64);
                }
                imgB64 = plainB64;
            }
        }

        ++st->judged;
        ++processedCount_;
        ++reportCount_;

        // —— 上报: 归一报告 -> 总线 -> 装配根直通转 egress(带任务级 URL/token) ——
        const auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        JsonPtr rep = assembleYyReport(st->route.taskName, st->route.sipId, st->route.channel,
                                       name, sn, bus, it->second.type,
                                       static_cast<int>(st->judged),
                                       static_cast<int>(st->route.pointTotal), r, nowMs,
                                       imgB64);
        Message ev;
        ev.type = MsgType::EVENT;
        ev.origin = ProtocolId::MQTT;
        ev.payload.topic = topics::kEvtInspectionReport;
        ev.payload.json = rep;
        ev.egressUrl   = st->route.alarmUpload;   // ★ 永耀报告必须 POST 到这里, 不能当 MQTT 发
        ev.egressToken = reportToken_;
        if (bus_) bus_->publish(ev);
        logx::info("", "[preset %d/bus %d] judged: %s -> reported (%zu/%zu) img=%zuB",
                   sn, bus, r.alarmType.c_str(),
                   st->judged, st->route.pointTotal, imgB64.size());
    }

    releaseFrame();                                    // 该预置位所有业务点判完, 帧归池
    markDone(routeId);
}

} // namespace iotbox
