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

namespace iotbox {

namespace {

// 平台字段既可能是数字也可能是字符串（task_name 实测出现过 "54"），统一收成 int
static int jsonInt(const Json& v, int def = 0) {
    if (v.type() == Json::Type::STRING) { try { return std::stoi(v.asString("")); } catch (...) { return def; } }
    return static_cast<int>(v.asInt(def));
}

} // namespace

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
        Json& t = tasks[i];
        RouteContext st;
        st.route.taskId     = batchId_ + "#" + t.at("cameraChannel").asString("");
        st.route.taskName   = t.at("taskName").asString("");
        st.route.sipId      = t.at("cameraSipId").asString("");
        st.route.channel    = t.at("cameraChannel").asString("");
        st.route.alarmUpload= t.at("alarmUpload").asString("");
        auto cm = channelMap_.find(st.route.channel);
        st.route.localChannel = (cm == channelMap_.end()) ? 1 : cm->second;   // camera.json 映射
        st.route.presets.reserve(static_cast<std::size_t>(t.at("presetCount").asInt(0)));

        Json& ps = t["presets"];
        for (std::size_t k = 0; k < ps.size(); ++k) {
            const int id   = jsonInt(ps[k].at("presetId"), 0);
            const int bus  = jsonInt(ps[k].at("presetBusId"), id);
            // 业务号 -> 设备侧预置位号: 标定表是唯一权威(busId != presetSn 时不至于转错位)
            const auto it = calibrations_.find(std::to_string(st.route.localChannel) + ":" + std::to_string(bus));
            const int presetSn = (it == calibrations_.end() || it->second.presetSn <= 0) ? bus : it->second.presetSn;
            std::string standardImg;
            if (it != calibrations_.end() && !standardRoot_.empty()) {
                standardImg = it->second.standardImg;
                if (!standardImg.empty()) {
                    standardImg = standardRoot_ +
                        ((standardRoot_.back() == '/') ? "" : "/") + standardImg;
                }
            }
            // 按物理预设位归组: 同一 presetSn 只转台/抓图/ECC/推理一次, 其下的点各判定各上报。
            ChannelPreset* grp = nullptr;
            for (auto& gp : st.route.presets) if (gp.presetSn == presetSn) { grp = &gp; break; }
            if (!grp) {
                ChannelPreset np;
                np.presetSn = presetSn;
                np.standardImg = standardImg;      // 同一 presetSn 的 standardImg 恒相同(实测 71/71)
                st.route.presets.push_back(std::move(np));
                grp = &st.route.presets.back();
            }
            ChannelPoint pt;
            pt.busId = bus;
            pt.name  = ps[k].at("presetName").asString("预置位" + std::to_string(bus));
            grp->points.push_back(std::move(pt));
            ++st.route.pointTotal;
        }

        if (st.route.presets.empty()) continue;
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
