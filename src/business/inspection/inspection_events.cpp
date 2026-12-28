// inspection_events.cpp — 编排者的"结果"侧：采图回流、识别回流、业务判定与收口
//
// 编排者只做调度/状态/判定/收口：
//   evt/yy-captured   采图成功 -> Snapshot 组构造 ReportRequest；普通组投 cmd/yy-infer（帧所有权转移）
//   evt/yy-recognized 识别结果 -> 锁内查路线/点表、逐点 judge、构造值快照 ReportRequest；
//                     解锁后提交 ReportUnit；再短暂加锁按提交结果更新 judged/skipped/reportCount 并 markDone
// 帧所有权全部走 FrameLease；构造 ReportRequest 时移动给 ReportUnit，提交失败由 submit 释放并计 skipped。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"

#include <string>
#include <utility>
#include <vector>

namespace iotbox {

const InspectionPreset*
InspectionOrchestrator::findPreset(const ChannelRoute& route, int presetSn) {
    for (const auto& g : route.presets) if (g.presetSn == presetSn) return &g;
    return nullptr;
}

// 调用方必须持 mtx_；把已提交（或提交失败）的结果一次性落到路线/全局计数。
void InspectionOrchestrator::commitReportOutcomeLocked(const std::string& routeId,
                                                       std::size_t skippedNow,
                                                       std::size_t judgedNow,
                                                       std::size_t reportNow,
                                                       bool submitted) {
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) return;             // 等锁期间已停止/换批: 路线已由 abortRoutes 收口

    st->skipped += skippedNow;
    if (judgedNow > 0) {
        if (submitted) {
            st->judged += judgedNow;
            processedCount_ += judgedNow;
            reportCount_ += reportNow;         // "已交接给 ReportUnit 的平台报告点数"，不代表网络已送达
        } else {
            st->skipped += judgedNow;          // 报告队列拒绝/未接线: 回滚为 skipped，帧已在 submit 内释放
            logx::warn("orchestrator", "report submit failed -> %zu point(s) counted as skipped (route %s)",
                       judgedNow, routeId.c_str());
        }
    }
    markDone(routeId);
}

void InspectionOrchestrator::onCaptured(CapturedEvent& ev) {
    std::unique_lock<std::recursive_mutex> g(mtx_);
    const std::string routeId = ev.routeId;
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) {                    // 已停止/已换任务 -> 陈旧帧自动归池
        ev.frame.reset();
        return;
    }

    const int sn = ev.presetSn;
    const InspectionPreset* grp = findPreset(st->route, sn);
    if (!grp) {                                // 不应发生: 路线正是按同一份 presets 建的
        logx::warn("", "[preset %d] captured group missing in route -> frame released", sn);
        ev.frame.reset();
        return;
    }
    const std::size_t nPts = grp->points.size();

    // —— 采图失败(3 次仍糊/抓图错): 该物理位下的所有点一起跳过; 采图单元继续下一个 ——
    if (!ev.ok) {
        logx::warn("", "[preset %d] capture abandoned (attempts=%d clarity=%.0f) -> %zu point(s) skipped",
                   sn, ev.attempts, ev.clarity, nPts);
        st->skipped += nPts;
        markDone(routeId);
        return;
    }

    // —— Snapshot 组(平台发 Snapshot 不会混别的 algo): 不推理，整帧交给 ReportUnit 处理 ——
    //   由 ReportUnit 统一做：原图拷贝一次上传(captureOnly/snapshotOnly)、平台截图报告(非 captureOnly)。
    if (!grp->points.empty() && grp->points.front().snapshotOnly) {
        ReportRequest req;
        req.meta.taskName      = st->route.taskName;
        req.meta.sipId         = st->route.sipId;
        req.meta.channel       = st->route.channel;
        req.meta.localChannel  = st->route.localChannel;
        req.meta.presetSn      = sn;
        req.meta.totalPoints   = static_cast<int>(st->route.pointTotal);
        req.meta.alarmUpload   = st->route.alarmUpload;
        req.meta.token         = reportToken_;
        req.meta.imageUploadUrl = st->route.imageUpload;
        req.meta.silentUploadUrl = silentUploadUrl_;
        req.captureOnly        = st->route.captureOnly;
        req.uploadOriginal     = true;

        const std::size_t baseJudged = st->judged;
        std::size_t judgedNow = 0;
        for (const auto& pt : grp->points) {
            ReportPointVerdict v;
            v.busId   = pt.busId;
            v.name    = pt.name;
            v.calType = 0;
            v.verdict.matched    = true;
            v.verdict.alarmType  = "Snapshot";
            v.verdict.alarmValue = "";
            v.verdict.alarmDesc  = "";
            ++judgedNow;
            v.platformSeq = static_cast<int>(baseJudged + judgedNow);
            v.toPlatform  = !st->route.captureOnly;   // 采集线只传图，不发判定报告
            req.points.push_back(std::move(v));
        }
        const std::size_t reportNow = st->route.captureOnly ? 0 : judgedNow;
        req.frame = std::move(ev.frame);

        g.unlock();
        bool submitted = false;
        if (judgedNow > 0) {
            if (reportUnit_) {
                StageTimer t(stages_, kStageSubmit);
                submitted = reportUnit_->submit(std::move(req));
            } else {
                req.frame.reset();
                logx::warn("orchestrator", "report unit not attached -> snapshot request dropped");
            }
        } else {
            req.frame.reset();
        }
        g.lock();
        commitReportOutcomeLocked(routeId, 0, judgedNow, reportNow, submitted);
        return;
    }

    // —— 有帧: 一次推理服务该物理位下的全部业务点(帧所有权随请求转移) ——
    InferRequest ir;
    ir.routeId  = routeId;
    ir.presetSn = sn;
    ir.channel  = ev.channel;
    ir.dx       = ev.dx;
    ir.dy       = ev.dy;
    ir.frame    = std::move(ev.frame);
    // 不带 points: 点表由编排者自己保管(ChannelRoute.presets), 请求只负责"哪张图、偏多少"。
    const int posted = inferUnit_ ? inferUnit_->post(std::move(ir)) : -1;
    if (posted != 0) {
        // 推理队列拒绝(容量/策略)或未接线: 本预置位整组跳过, 帧由 ir.frame 归还, 避免路线永远不收口。
        logx::warn("", "[preset %d] infer queue rejected -> %zu point(s) skipped", sn, nPts);
        ir.frame.reset();
        st->skipped += nPts;
        markDone(routeId);
        return;
    }
    phase_ = InspPhase::DETECTING;
}

void InspectionOrchestrator::onRecognized(RecognizedEvent& ev) {
    std::unique_lock<std::recursive_mutex> g(mtx_);
    const std::string routeId = ev.routeId;
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) {                    // 已停止/已换任务 -> 丢弃, 不上报, 帧自动归还
        ev.frame.reset();
        return;
    }

    const int sn = ev.presetSn;
    const int ch = ev.channel;
    const float dx = ev.dx, dy = ev.dy;

    // 点表不再随事件传: 从本路线自己的 presets 里按 presetSn 取回(与采图时同一份数据)。
    const InspectionPreset* grp = findPreset(st->route, sn);
    if (!grp) {                                // 不该发生: 路线与 presets 同源
        logx::warn("", "[preset %d] recognized group missing in route -> frame released", sn);
        ev.frame.reset();
        return;
    }

    // 识别只跑了一次(整个物理预置位), 事件里的 recs 供该位下所有业务点复用。
    const std::vector<YyRecognition>& recs = ev.recs;

    // —— 锁内只做: 查路线/标定、judge、阈值分流、构造值快照(不编码/不网络/不入队) ——
    ReportRequest req;
    req.meta.taskName       = st->route.taskName;
    req.meta.sipId          = st->route.sipId;
    req.meta.channel        = st->route.channel;
    req.meta.localChannel   = st->route.localChannel;
    req.meta.presetSn       = sn;
    req.meta.totalPoints    = static_cast<int>(st->route.pointTotal);
    req.meta.alarmUpload    = st->route.alarmUpload;
    req.meta.token          = reportToken_;
    req.meta.imageUploadUrl = st->route.imageUpload;
    req.meta.silentUploadUrl = silentUploadUrl_;
    req.captureOnly         = st->route.captureOnly;

    const std::size_t baseJudged = st->judged;
    std::size_t skippedNow = 0;
    std::size_t judgedNow  = 0;
    std::size_t reportNow  = 0;

    const std::vector<InspectionPoint>& pts = grp->points;
    for (std::size_t k = 0; k < pts.size(); ++k) {
        // Snapshot 组在 onCaptured 已走 ReportUnit, 不会进推理/判定; 走到这里的都是判定点。
        const int bus = pts[k].busId;
        const std::string name = pts[k].name;   // beginBatch 已兜底成 "预置位<bus>"

        auto it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(bus));
        if (it == calibrations_.end()) {
            logx::warn("", "[preset %d/bus %d] recognized but no calibration -> skipped", sn, bus);
            ++skippedNow;
            continue;
        }
        // 推理失败与“正常未检出”严格分离：整帧失败(failedTypeMask=0)跳过全部点；
        //   部分失败只跳过受影响类型，绝不能用空 recs 生成“未检出/读数 0”的平台报告。
        if (ev.status != InferenceStatus::Success) {
            const unsigned typeBit = (it->second.type > 0 && it->second.type < 32)
                ? (1u << it->second.type) : 0u;
            const bool allFailed = (ev.failedTypeMask == 0);
            const bool thisFailed = allFailed || (typeBit != 0 && (ev.failedTypeMask & typeBit));
            if (thisFailed) {
                logx::warn("", "[preset %d/bus %d] inference %s (failedTypes=%s) -> skipped, no report",
                           sn, bus, inferenceStatusName(ev.status),
                           InspectionJudge::maskToString(ev.failedTypeMask).c_str());
                ++skippedNow;
                continue;
            }
        }
        YyJudgeResult r;
        {
            StageTimer t(stages_, kStageJudge);
            r = judge_.judge(recs, it->second,
                             static_cast<float>(dx), static_cast<float>(dy));
        }

        // —— 静默检测双阈值分流（两个条件各自独立判断，都取 >=）——
        //   未检出/未匹配(detected=false): 不参与阈值，照旧上报永耀；
        //   检出(detected=true): >= high 双报；[low, high) 只传 silent；< low 两边都不发。
        const bool toPlatform = !r.detected || (r.confidence >= confidenceHigh_);
        const bool toOurs     = r.detected && (r.confidence >= confidenceLow_);

        ReportPointVerdict v;
        v.busId      = bus;
        v.name       = name;
        v.calType    = it->second.type;
        v.verdict    = r;
        v.toPlatform = toPlatform;
        v.toOurs     = toOurs;
        ++judgedNow;
        v.platformSeq = static_cast<int>(baseJudged + judgedNow);
        if (toPlatform) ++reportNow;
        if (toOurs) {
            // result_text: 文案优先，退回读数，再退回 alarm_type（服务端不接受空串）
            v.silentText = !r.alarmDesc.empty() ? r.alarmDesc
                         : (!r.alarmValue.empty() ? r.alarmValue : r.alarmType);
        }
        req.points.push_back(std::move(v));

        if (!toPlatform && !toOurs) {
            logx::info("", "[preset %d/bus %d] judged: %s conf=%.2f < low(%.2f) -> dropped",
                       sn, bus, r.alarmType.c_str(), static_cast<double>(r.confidence),
                       static_cast<double>(confidenceLow_));
        }
    }
    req.frame = std::move(ev.frame);

    // —— 解锁后提交 ReportUnit: 编码/拷贝/组报告/入上传队列都不占 orchestration 锁 ——
    g.unlock();
    bool submitted = false;
    if (judgedNow > 0) {
        if (reportUnit_) {
            StageTimer t(stages_, kStageSubmit);
            submitted = reportUnit_->submit(std::move(req));
        } else {
            req.frame.reset();
            logx::warn("orchestrator", "report unit not attached -> judged points counted as skipped");
        }
    } else {
        req.frame.reset();                     // 全部 skipped: 无需报告任务, 立即归还帧
    }

    // —— 短暂回锁: 按提交结果更新计数并尝试收口(DONE 表示判定完成 + 报告任务已接收) ——
    g.lock();
    commitReportOutcomeLocked(routeId, skippedNow, judgedNow, reportNow, submitted);
}

} // namespace iotbox