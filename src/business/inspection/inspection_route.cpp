// inspection_route.cpp — 编排者的"计划"侧：把一条命令折成 N 条 ChannelRoute，再整条投给采图单元
//
// 这里只做结构与归并，不碰帧、不碰判定：
//   tasks[] -> 每通道一条 ChannelRoute -> 按 presetSn 归并物理预置位 -> cmd/yy-run 一次入队
// 归并在编排者做（而不是靠下发顺序相邻），保证平台乱序下发也不会重复采图。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"

#include <chrono>
#include <string>
#include <unordered_map>
#include <vector>

namespace iotbox {

namespace {

// 平台字段既可能是数字也可能是字符串（task_name 实测出现过 "54"），统一收成 int
static int jsonInt(const Json& v, int def = 0) {
    if (v.type() == Json::Type::STRING) { try { return std::stoi(v.asString("")); } catch (...) { return def; } }
    return static_cast<int>(v.asInt(def));
}

// 新协议: task 级 algo 串 -> 标定 type 位掩码(多个 algo 取并集)
//   "bmwh,jsxs" = type8|type7。认不出的名字只告警, 不影响其它 algo;
//   整条 task 一个都不认识时返回 0, 调用方据此不产生点位(避免拿错模型去判)。
static unsigned algoMaskOf(Json t) {          // 取副本: Json 数组下标只有非 const 版
    Json algos = t.at("algos");               // 副本: Json 数组下标只有非 const 版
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

} // namespace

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
std::vector<InspectionOrchestrator::ChannelPoint> InspectionOrchestrator::pointsOfPreset(
        int localChannel, int sn, unsigned mask, const std::string& presetName,
        const std::unordered_map<std::string, YyCalibration>& cals) {
    std::vector<ChannelPoint> pts;

    // 截图点不查标定表：平台说这个位要 Snapshot，有没有标定点都得转过去拍一张。
    if (mask & InspectionJudge::kAlgoSnapshot) {
        ChannelPoint pt;
        pt.busId = 0;                    // 无业务点，报告里 preset_bus_id = 0
        pt.name  = presetName;
        pt.snapshotOnly = true;
        pts.push_back(std::move(pt));
    }

    for (const auto& kv : cals) {
        const YyCalibration& c = kv.second;
        if (c.localChannel != localChannel || c.type <= 0) continue;
        const int csn = (c.presetSn > 0) ? c.presetSn : c.busId;
        if (csn != sn) continue;
        if (!(mask & (1u << c.type))) continue;          // algo 之外的点不判(省一次无效上报)
        ChannelPoint pt;
        pt.busId = c.busId;
        pt.name  = presetName;
        pts.push_back(std::move(pt));
    }
    return pts;
}

// 一条平台 task -> 一条路线。只做数据变形, 不碰总线/时序/计数。
//   nullopt: algo 全认不出, 或标定里没有该预置位的匹配点 —— 这条 task 不产生任何动作。
std::optional<InspectionOrchestrator::ChannelRoute> InspectionOrchestrator::buildRoute(Json& t) {
    ChannelRoute r;
    const std::string chName   = t.at("cameraChannel").asString("");
    const std::string taskName = t.at("taskName").asString("");
    // 同一通道一次下发多条任务(现场实测就是两条)时, 只按"批次#通道"拼 id 会撞成一条,
    //   第二条永远进不了 done -> 整批卡在 DETECTING。task_name 是平台侧任务号, 天然唯一。
    r.taskId = batchId_ + "#" + chName;
    if (!taskName.empty()) r.taskId += "#" + taskName;
    r.taskName    = taskName;
    r.sipId       = t.at("cameraSipId").asString("");
    r.channel     = chName;
    r.alarmUpload = t.at("alarmUpload").asString("");
    // Snapshot 截图点也要传图归档: 巡检线默认走 inspection/upload(与 /snapshot_task_config 同一口)。
    //   普通点永远不会调用上传, 所以这里填上不影响判定与报告。
    r.imageUpload = snapshotUploadUrl_;
    r.uploadKind  = ImageUploadKind::INSPECTION;
    auto cm = channelMap_.find(r.channel);
    r.localChannel = (cm == channelMap_.end()) ? 1 : cm->second;   // camera.json 映射
    r.presets.reserve(static_cast<std::size_t>(t.at("presetCount").asInt(0)));

    // 任务只给"预置位 + 算法": 该位要判哪些点, 由标定按 通道 + 设备预置位 + type 展开。
    // algo 全认不出时宁可不跑, 也不拿错的模型去判。
    const unsigned mask = algoMaskOf(t);
    if (mask == 0) {
        logx::warn("orchestrator", "task %s: 没有可识别的 algo, 不产生巡检点", taskName.c_str());
        return std::nullopt;
    }

    // 同一物理预置位只转台/抓图/ECC/推理一次, 其下的点各判定各上报
    auto groupFor = [&r](int sn, const std::string& standardImg) -> ChannelPreset& {
        for (auto& gp : r.presets) if (gp.presetSn == sn) return gp;
        ChannelPreset np;
        np.presetSn = sn;
        np.standardImg = standardImg;
        r.presets.push_back(std::move(np));
        return r.presets.back();
    };

    Json& ps = t["presets"];
    for (std::size_t k = 0; k < ps.size(); ++k) {
        // 转台只看平台给的 preset_id: 设备预置位号就是它, 不经 busId 反查标定
        const int sn = jsonInt(ps[k].at("presetId"), 0);
        const std::string pname = ps[k].at("presetName").asString("预置位" + std::to_string(sn));

        std::vector<ChannelPoint> pts = pointsOfPreset(r.localChannel, sn, mask, pname, calibrations_);
        if (pts.empty()) {
            logx::warn("orchestrator", "preset %d: 标定里没有 algo[%s] 对应的点 -> 跳过",
                       sn, InspectionJudge::maskToString(mask).c_str());
            continue;
        }
        ChannelPreset& grp = groupFor(sn, standardImageOf(r.localChannel, sn,
                                                          calibrations_, standardRoot_));
        for (auto& pt : pts) grp.points.push_back(std::move(pt));
        r.pointTotal += pts.size();
    }

    if (r.presets.empty()) return std::nullopt;
    return r;
}

void InspectionOrchestrator::beginBatch(Json& cmdJson) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    // 忙时拒绝: 上一单没跑完又来一条, 不打断当前路线(截断只会产出半份报告), 记日志丢弃。
    // 平台一次下发已含全部通道; 要中途停止用 cmd/inspection-stop, 不要靠重复下发覆盖。
    if (phase_ != InspPhase::IDLE && phase_ != InspPhase::DONE) {
        logx::warn("orchestrator", "cmd/inspection rejected: busy (phase=%d, processed=%zu)",
                   static_cast<int>(phase_), processedCount_);
        return;
    }
    abortRoutes();                                 // 清上一单可能残留的路线状态

    batchId_ = cmdJson.at("message_id").asString("");
    if (batchId_.empty()) batchId_ = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());

    Json& tasks = cmdJson["tasks"];
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        auto built = buildRoute(tasks[i]);
        if (!built) continue;                       // 该 task 在当前标定下没有可跑的点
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

// 图片采集 / 静默检测：一条 task -> 一条 ChannelRoute（每个预置位一个截图点）。
//   与巡检 buildRoute 的区别：不查标定表、不算 algo 掩码、不取标准图 ——
//   这条线的产物只是"图 + 通道 + 预置位号"，判不判由平台另说。
//   忙时直接丢弃：云台只有一个，插进正在跑的巡理会互相打断，而采集是每天一次的例行事。
void InspectionOrchestrator::beginSnapshotBatch(Json& cmdJson) {
    beginCaptureBatch(cmdJson, ImageUploadKind::INSPECTION, snapshotUploadUrl_, "snapshot");
}

void InspectionOrchestrator::beginSilentBatch(Json& cmdJson) {
    beginCaptureBatch(cmdJson, ImageUploadKind::SILENT, silentUploadUrl_, "silent");
}

void InspectionOrchestrator::beginCaptureBatch(Json& cmdJson, ImageUploadKind kind,
                                               const std::string& defaultUrl, const char* tag) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    if (phase_ != InspPhase::IDLE && phase_ != InspPhase::DONE) {
        logx::warn("orchestrator", "cmd/%s dropped: busy (phase=%d, processed=%zu)",
                   tag, static_cast<int>(phase_), processedCount_);
        return;
    }
    abortRoutes();

    batchId_ = cmdJson.at("message_id").asString("");
    if (batchId_.empty()) batchId_ = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());

    Json& tasks = cmdJson["tasks"];
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        Json&  t = tasks[i];
        ChannelRoute r;
        r.taskName   = t.at("taskName").asString("");
        r.sipId      = t.at("cameraSipId").asString("");
        r.channel    = t.at("cameraChannel").asString("");
        r.imageUpload = t.at("uploadUrl").asString("");   // 空 = 回落全局配置
        r.silentSnapshot = true;                          // 只传图, 不出判定报告
        r.uploadKind = kind;
        if (kind == ImageUploadKind::SILENT) {
            // 服务端校验 result_text 非空; 采集阶段还没跑检测, 先给占位值
            const std::string rt = t.at("resultText").asString("");
            r.resultText = rt.empty() ? "no_detection" : rt;
        }
        r.taskId = batchId_ + "#" + tag + "#" + r.channel;
        if (!r.taskName.empty()) r.taskId += "#" + r.taskName;
        auto cm = channelMap_.find(r.channel);
        r.localChannel = (cm == channelMap_.end()) ? 1 : cm->second;

        Json& ps = t["presets"];
        for (std::size_t k = 0; k < ps.size(); ++k) {
            const int sn = jsonInt(ps[k].at("presetId"), 0);
            if (sn <= 0) continue;                        // 没有预置位号就转不过去
            ChannelPreset gp;
            gp.presetSn = sn;
            ChannelPoint pt;
            pt.busId = 0;                                 // 采集没有业务点
            pt.name  = ps[k].at("presetName").asString("预置位" + std::to_string(sn));
            pt.snapshotOnly = true;
            gp.points.push_back(std::move(pt));
            r.presets.push_back(std::move(gp));
            ++r.pointTotal;
        }
        if (r.presets.empty()) {
            logx::warn("orchestrator", "%s task %s: 没有有效预置位 -> 跳过",
                       tag, r.taskName.c_str());
            continue;
        }
        // 出口地址：任务给了就用任务的，否则用 config 里对应接口的默认值
        if (r.imageUpload.empty()) r.imageUpload = defaultUrl;
        RouteContext st;
        st.route = std::move(r);
        routes_.push_back(std::move(st));
    }

    if (routes_.empty()) {
        logx::warn("orchestrator", "%s command %s has no executable preset", tag, batchId_.c_str());
        return;
    }
    running_ = true;
    phase_ = InspPhase::MOVING;
    logx::info("orchestrator", "%s command %s: %zu route(s) dispatched",
               tag, batchId_.c_str(), routes_.size());
    for (auto& st : routes_) dispatchRoute(st.route);
}

bool InspectionOrchestrator::dispatchRoute(ChannelRoute& r) {
    auto it = captureUnits_.find(r.localChannel);
    YyCaptureUnit* cap = (it != captureUnits_.end()) ? it->second : nullptr;
    if (!cap) {
        // 没有该通道的采图单元: 整条路线计失败, 不静默卡死
        RouteContext* st = nullptr;
        for (auto& s : routes_) if (&s.route == &r) { st = &s; break; }
        if (st) { st->skipped = st->route.pointTotal; st->done = true; }
        abortedCount_ += r.pointTotal;
        logx::warn("orchestrator", "route %s: no capture unit for channel %d, "
                   "%zu point(s) counted aborted (no failure report sent)",
                   r.taskId.c_str(), r.localChannel, r.pointTotal);
        return false;
    }
    Task q;
    q.type = MsgType::COMMAND;
    q.payload.topic = topics::kCmdYyRun;
    Json run = Json::object();
    run["routeId"] = Json(r.taskId);
    run["taskId"]  = Json(r.taskId);
    run["epoch"]   = Json(static_cast<std::int64_t>(epoch_));
    run["channel"] = Json(r.localChannel);
    run["presets"] = Json::array();
    for (const auto& g : r.presets) {
        Json o = Json::object();
        o["presetSn"] = Json(g.presetSn);
        o["standardImg"] = Json(g.standardImg);
        Json pts = Json::array();
        for (const auto& pt : g.points) {
            Json x = Json::object();
            x["busId"] = Json(pt.busId);
            x["name"]  = Json(pt.name);
            x["snapshot"] = Json(pt.snapshotOnly);   // 截图点: 采图单元照拍, 编排者不推理
            pts.push_back(x);
        }
        o["points"] = pts;
        run["presets"].push_back(o);
    }
    q.payload.json = makeJson(std::move(run));
    cap->post(q);                       // 整条路线一次入队; 单元内部逐 waypoint 执行
    return true;
}

} // namespace iotbox
