// inspection_route.cpp — 编排者的"计划"侧：归一 JSON -> 强类型批次 -> N 条 ChannelRoute -> 投给采图单元
//
// 三段：
//   parseInspectionBatch / parseSnapshotBatch : 归一 JSON -> 强类型 Batch（只做结构校验，不碰标定）
//   beginBatch / beginSnapshotBatch           : 结合标定表/通道映射把 Batch 展开成 ChannelRoute
//   dispatchRoute                             : 把 ChannelRoute 转成 RunRequest 投给采图单元
// 归并在编排者做（而不是靠下发顺序相邻），保证平台乱序下发也不会重复采图。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"

#include <algorithm>
#include <chrono>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace iotbox {

namespace {

// 平台字段既可能是数字也可能是字符串（task_name 实测出现过 "54"），统一收成 int
int jsonInt(const Json& v, int def = 0) {
    if (v.type() == Json::Type::STRING) { try { return std::stoi(v.asString("")); } catch (...) { return def; } }
    return static_cast<int>(v.asInt(def));
}

// 归一后的 algos[] -> 标定 type 位掩码（多个 algo 取并集）
//   认不出的名字只告警，不影响其它 algo；整条 task 一个都不认识时返回 0。
unsigned algoMaskOf(const Json& rawAlgos) {
    Json algos = rawAlgos;                  // 取副本: Json 数组下标只有非 const 版
    if (!algos.isArray()) return 0;
    unsigned mask = 0;
    for (std::size_t i = 0; i < algos.size(); ++i) {
        const std::string name = algos[i].asString("");
        const unsigned m = InspectionJudge::algoTypeMask(name);
        if (m == 0) {
            logx::warn("orchestrator", "unknown algo \"%s\" (忽略)", name.c_str());
            continue;
        }
        mask |= m;
    }
    return mask;
}

// 预置位表：presetId 必须 > 0（没有预置位号就转不过去）；无效项告警跳过，不丢整批。
std::vector<PresetRef> parsePresets(const Json& rawPresets, const char* tag,
                                    const std::string& taskName) {
    std::vector<PresetRef> out;
    Json ps = rawPresets;
    if (!ps.isArray()) {
        logx::warn("orchestrator", "%s task %s: presets 不是数组 -> 跳过", tag, taskName.c_str());
        return out;
    }
    for (std::size_t k = 0; k < ps.size(); ++k) {
        Json p = ps[k];
        const int sn = jsonInt(p.at("presetId"), 0);
        if (sn <= 0) {
            logx::warn("orchestrator", "%s task %s: presetId 无效(%d) -> 跳过该预置位",
                       tag, taskName.c_str(), sn);
            continue;
        }
        PresetRef r;
        r.presetSn   = sn;
        r.presetName = p.at("presetName").asString("预置位" + std::to_string(sn));
        out.push_back(std::move(r));
    }
    return out;
}

} // namespace

// ==================================================================
//  归一 JSON -> 强类型业务模型（结构校验在这里收口；不依赖标定表）
// ==================================================================
bool InspectionOrchestrator::parseInspectionBatch(const Json& json, InspectionBatch& out) {
    out = InspectionBatch{};
    Json tasks = json.at("tasks");
    if (!tasks.isArray()) return false;
    out.batchId = json.at("message_id").asString("");

    for (std::size_t i = 0; i < tasks.size(); ++i) {
        Json t = tasks[i];
        InspectionTaskSpec spec;
        spec.taskName      = t.at("taskName").asString("");
        spec.cameraSipId   = t.at("cameraSipId").asString("");
        spec.cameraChannel = t.at("cameraChannel").asString("");
        spec.alarmUpload   = t.at("alarmUpload").asString("");
        if (spec.cameraChannel.empty()) {
            logx::warn("orchestrator", "inspection task %s: cameraChannel 为空 -> 跳过",
                       spec.taskName.c_str());
            continue;
        }
        spec.algoMask = algoMaskOf(t.at("algos"));
        if (spec.algoMask == 0) {
            logx::warn("orchestrator", "task %s: 没有可识别的 algo, 不产生巡检点",
                       spec.taskName.c_str());
            continue;
        }
        spec.presets = parsePresets(t.at("presets"), "inspection", spec.taskName);
        if (spec.presets.empty()) {
            logx::warn("orchestrator", "inspection task %s: 没有有效预置位 -> 跳过",
                       spec.taskName.c_str());
            continue;
        }
        out.tasks.push_back(std::move(spec));
    }
    return true;
}

bool InspectionOrchestrator::parseSnapshotBatch(const Json& json, SnapshotBatch& out) {
    out = SnapshotBatch{};
    Json tasks = json.at("tasks");
    if (!tasks.isArray()) return false;
    out.batchId = json.at("message_id").asString("");
    // kCmdSnapshot 固定拍全部摄像头全部预置位，不读任务的通道/预置位表；
    //   这里只从 tasks[] 里取第一个非空的出口地址与任务名（老报文带这些字段，新报文可能没有）。
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        Json t = tasks[i];
        if (out.taskName.empty())  out.taskName  = t.at("taskName").asString("");
        if (out.uploadUrl.empty()) out.uploadUrl = t.at("uploadUrl").asString("");
    }
    return true;
}

// ==================================================================
//  标定展开(预置位 + algo 掩码 -> 该位要判的业务点 / 截图点)
// ==================================================================

// 一个物理预置位的标准图：同位的标定点共用一张，取第一个非空并补上根目录
std::string InspectionOrchestrator::standardImageOf(
        int localChannel, int sn,
        const std::unordered_map<std::string, YyCalibration>& cals, const std::string& root) {
    std::string img;
    for (const auto& kv : cals) {
        const YyCalibration& c = kv.second;
        if (c.localChannel != localChannel || c.standardImg.empty()) continue;
        const int csn = (c.presetSn > 0) ? c.presetSn : c.busId;
        if (csn == sn) { img = c.standardImg; break; }
    }
    if (!img.empty() && !root.empty() && img.rfind(root, 0) != 0)
        img = root + ((root.back() == '/') ? "" : "/") + img;
    return img;
}

// 该位下要判的点：标定里 "通道+设备预置位" 命中、且 type 落在 algo 掩码内的那些
std::vector<InspectionPoint> InspectionOrchestrator::pointsOfPreset(
        int localChannel, int sn, unsigned mask, const std::string& presetName,
        const std::unordered_map<std::string, YyCalibration>& cals,
        unsigned supportedTypes) {
    std::vector<InspectionPoint> pts;

    // 平台下发 Snapshot 时不会混别的 algo；但 kAlgoAll 的掩码也包含 bit30，
    //   所以只有"纯 snapshot"才走截图点，组合掩码先剥掉截图位，避免 all 误退化成只截图。
    unsigned bizMask = mask;
    if (bizMask & InspectionJudge::kAlgoSnapshot) {
        if ((bizMask & ~InspectionJudge::kAlgoSnapshot) == 0u) {
            InspectionPoint pt;
            pt.busId = 0;                    // 无业务点，报告里 preset_bus_id = 0
            pt.name  = presetName;
            pt.snapshotOnly = true;
            pts.push_back(std::move(pt));
            return pts;
        }
        bizMask &= ~InspectionJudge::kAlgoSnapshot;
    }

    for (const auto& kv : cals) {
        const YyCalibration& c = kv.second;
        if (c.localChannel != localChannel || c.type <= 0) continue;
        const int csn = (c.presetSn > 0) ? c.presetSn : c.busId;
        if (csn != sn) continue;
        if (!(bizMask & (1u << c.type))) continue;       // algo 之外的点不判(省一次无效上报)
        if (!(supportedTypes & (1u << c.type))) {        // 当前推理实现无此类型能力: 不产生“未检出”假结论
            logx::warn("orchestrator",
                       "preset %d bus %d: type %d has no inference support (supported=%s) -> skipped",
                       sn, c.busId, c.type, InspectionJudge::maskToString(supportedTypes).c_str());
            continue;
        }
        InspectionPoint pt;
        pt.busId = c.busId;
        pt.name  = presetName;
        pts.push_back(std::move(pt));
    }
    return pts;
}

// 一条强类型巡检 task -> 一条路线（结合标定表展开点位；纯数据变形, 不碰总线/时序/计数）
//   nullopt: 通道不在 camera.json 映射里, 或标定里没有该任务任何预置位的匹配点。
std::optional<InspectionOrchestrator::ChannelRoute>
InspectionOrchestrator::buildRoute(const InspectionTaskSpec& t) {
    ChannelRoute r;
    const std::string& chName = t.cameraChannel;
    r.taskId = batchId_ + "#" + chName;
    // 同一通道一次下发多条任务(现场实测就是两条)时, 只按"批次#通道"拼 id 会撞成一条,
    //   第二条永远进不了 done -> 整批卡在 DETECTING。task_name 是平台侧任务号, 天然唯一。
    if (!t.taskName.empty()) r.taskId += "#" + t.taskName;
    r.taskName    = t.taskName;
    r.sipId       = t.cameraSipId;
    r.channel     = chName;
    r.alarmUpload = t.alarmUpload;
    // Snapshot 截图点也要传图归档: 巡检线默认走 inspection/upload(与 /snapshot_task_config 同一口)。
    //   普通点永远不会调用上传, 所以这里填上不影响判定与报告。
    r.imageUpload = snapshotUploadUrl_;

    // 通道映射必须是 camera.json 里显式配过的; 找不到就告警跳过, 不猜默认通道(猜错会拍错云台)。
    auto cm = channelMap_.find(r.channel);
    if (cm == channelMap_.end()) {
        logx::warn("orchestrator", "task %s: 通道 %s 不在 camera.json 映射里 -> 跳过",
                   r.taskName.c_str(), r.channel.c_str());
        return std::nullopt;
    }
    r.localChannel = cm->second;

    // 任务只给"预置位 + 算法": 该位要判哪些点, 由标定按 通道 + 设备预置位 + type 展开。
    // algo 全认不出时宁可不跑, 也不拿错的模型去判。
    const unsigned mask = t.algoMask;
    if (mask == 0) {
        logx::warn("orchestrator", "task %s: 没有可识别的 algo, 不产生巡检点", t.taskName.c_str());
        return std::nullopt;
    }

    // 同一物理预置位只转台/抓图/ECC/推理一次, 其下的点各判定各上报
    auto groupFor = [&r](int sn, const std::string& standardImg) -> InspectionPreset& {
        for (auto& gp : r.presets) if (gp.presetSn == sn) return gp;
        InspectionPreset np;
        np.presetSn = sn;
        np.standardImg = standardImg;
        r.presets.push_back(std::move(np));
        return r.presets.back();
    };

    for (const PresetRef& pref : t.presets) {
        // 转台只看平台给的 preset_id: 设备预置位号就是它, 不经 busId 反查标定
        const int sn = pref.presetSn;
        std::vector<InspectionPoint> pts = pointsOfPreset(r.localChannel, sn, mask,
                                                          pref.presetName, calibrations_,
                                                          supportedTypes_);
        if (pts.empty()) {
            logx::warn("orchestrator", "preset %d: 标定里没有 algo[%s] 对应的点 -> 跳过",
                       sn, InspectionJudge::maskToString(mask).c_str());
            continue;
        }
        InspectionPreset& grp = groupFor(sn, standardImageOf(r.localChannel, sn,
                                                             calibrations_, standardRoot_));
        for (auto& pt : pts) grp.points.push_back(std::move(pt));
        r.pointTotal += pts.size();
    }

    if (r.presets.empty()) return std::nullopt;
    return r;
}

// ==================================================================
//  批次入口(强类型)：忙时拒绝/丢弃 + 折成 routes_ + 逐条下发
// ==================================================================
void InspectionOrchestrator::beginBatch(const InspectionBatch& batch) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    // 忙时拒绝: 上一单没跑完又来一条, 不打断当前路线(截断只会产出半份报告), 记日志丢弃。
    // 平台一次下发已含全部通道; 要中途停止用 cmd/inspection-stop, 不要靠重复下发覆盖。
    if (phase_ != InspPhase::IDLE && phase_ != InspPhase::DONE) {
        logx::warn("orchestrator", "cmd/inspection rejected: busy (phase=%d, processed=%zu)",
                   static_cast<int>(phase_), processedCount_);
        return;
    }
    abortRoutes();                                 // 清上一单可能残留的路线状态

    batchId_ = batch.batchId;
    if (batchId_.empty()) batchId_ = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());

    for (const InspectionTaskSpec& spec : batch.tasks) {
        auto built = buildRoute(spec);
        if (!built) continue;                       // 该 task 在当前标定/映射下没有可跑的点
        RouteContext st;
        st.route = std::move(*built);
        routes_.push_back(std::move(st));
    }

    if (routes_.empty()) {
        logx::warn("orchestrator", "command %s has no executable preset", batchId_.c_str());
        return;
    }
    running_ = true;
    phase_ = InspPhase::MOVING;
    logx::info("orchestrator", "command %s: %zu channel route(s) dispatched",
               batchId_.c_str(), routes_.size());

    for (auto& st : routes_) dispatchRoute(st.route);
}

// 图片采集(/snapshot_task_config)：固定拍"全部摄像头 × 各自全部预置位"。
//   摄像头 = camera.json 映射表(channelMap_) 里的全部通道；预置位 = 标定表里该通道的 distinct presetSn。
//   每个预置位一个截图点，只传图、不出判定报告；忙时直接丢弃(云台只有一个，不打断在跑的巡检)。
void InspectionOrchestrator::beginSnapshotBatch(const SnapshotBatch& batch) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    if (phase_ != InspPhase::IDLE && phase_ != InspPhase::DONE) {
        logx::warn("orchestrator", "cmd/snapshot dropped: busy (phase=%d, processed=%zu)",
                   static_cast<int>(phase_), processedCount_);
        return;
    }
    abortRoutes();

    batchId_ = batch.batchId;
    if (batchId_.empty()) batchId_ = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
    const std::string uploadUrl = batch.uploadUrl.empty() ? snapshotUploadUrl_ : batch.uploadUrl;
    if (uploadUrl.empty())
        logx::warn("orchestrator", "snapshot: 没有 upload_url（config snapshot_upload_url 也为空）-> 只拍不上传");

    for (const auto& kv : channelMap_) {
        const std::string& chName = kv.first;
        const int localCh = kv.second;

        // 该摄像头要拍的全部预置位 = 标定表里该通道出现过的 presetSn（去重升序）
        std::vector<int> sns;
        for (const auto& ckv : calibrations_) {
            const YyCalibration& c = ckv.second;
            if (c.localChannel != localCh) continue;
            const int sn = (c.presetSn > 0) ? c.presetSn : c.busId;
            if (sn > 0) sns.push_back(sn);
        }
        std::sort(sns.begin(), sns.end());
        sns.erase(std::unique(sns.begin(), sns.end()), sns.end());
        if (sns.empty()) {
            logx::warn("orchestrator", "snapshot: 通道 %s 没有标定预置位 -> 跳过", chName.c_str());
            continue;
        }

        ChannelRoute r;
        r.taskName     = batch.taskName;
        r.channel      = chName;
        r.localChannel = localCh;
        r.imageUpload  = uploadUrl;
        r.captureOnly  = true;                            // 只传图, 不出判定报告
        r.taskId = batchId_ + "#snapshot#" + chName;
        if (!r.taskName.empty()) r.taskId += "#" + r.taskName;
        for (int sn : sns) {
            InspectionPreset gp;
            gp.presetSn = sn;
            InspectionPoint pt;
            pt.busId = 0;                                 // 采集没有业务点
            pt.name  = "预置位" + std::to_string(sn);
            pt.snapshotOnly = true;
            gp.points.push_back(std::move(pt));
            r.presets.push_back(std::move(gp));
            ++r.pointTotal;
        }
        RouteContext st;
        st.route = std::move(r);
        routes_.push_back(std::move(st));
    }

    if (routes_.empty()) {
        logx::warn("orchestrator", "snapshot command %s has no executable preset", batchId_.c_str());
        return;
    }
    running_ = true;
    phase_ = InspPhase::MOVING;
    logx::info("orchestrator", "snapshot command %s: %zu camera route(s) dispatched (all presets each)",
               batchId_.c_str(), routes_.size());
    for (auto& st : routes_) dispatchRoute(st.route);
}

bool InspectionOrchestrator::dispatchRoute(ChannelRoute& r) {
    auto it = captureUnits_.find(r.localChannel);
    YyCaptureUnit* cap = (it != captureUnits_.end()) ? it->second : nullptr;
    if (!cap) {
        // 没有该通道的采图单元: 整条路线计失败并走统一收口，不静默卡死
        RouteContext* st = nullptr;
        for (auto& s : routes_) if (&s.route == &r) { st = &s; break; }
        const std::size_t used = st ? (st->judged + st->skipped) : 0;
        const std::size_t left = (st && st->route.pointTotal > used)
            ? (st->route.pointTotal - used) : (st ? 0 : r.pointTotal);
        if (st) st->skipped += left;
        abortedCount_ += left;
        logx::warn("orchestrator", "route %s: no capture unit for channel %d, "
                   "%zu point(s) counted aborted (no failure report sent)",
                   r.taskId.c_str(), r.localChannel, left);
        if (st) markDone(r.taskId);
        return false;
    }
    RunRequest req;
    req.epoch   = epoch_;
    req.routeId = r.taskId;
    req.channel = r.localChannel;
    req.presets = r.presets;
    const int posted = cap->post(std::move(req));       // 整条路线一次入队; 单元内部逐预置位执行
    if (posted != 0) {
        // 采图队列拒绝(容量/策略): 本路线全部计跳过并收口, 不能让路线永远停留在 MOVING。
        logx::warn("orchestrator", "route %s: capture unit queue rejected (channel %d)",
                   r.taskId.c_str(), r.localChannel);
        for (auto& s : routes_) {
            if (&s.route != &r) continue;
            const std::size_t left = s.route.pointTotal - s.judged - s.skipped;
            s.skipped += left;
            abortedCount_ += left;
            markDone(s.route.taskId);
            break;
        }
        return false;
    }
    return true;
}

} // namespace iotbox