// business.cpp — L2 业务层实现：句柄打包 / 编排状态机 / 流媒体取帧 / 多线程检测 / 设备控制
#include "iotbox/business/business.h"
#include "iotbox/core/logx.h"
#include "iotbox/vision/offset_estimator.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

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
//  InspectionOrchestrator(编排者)
// ==================================================================
void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    WorkerUnitBase::init(rt);                 // 建本单元输入队列
    if (input_) {
        // 背压丢弃: evt/yy-recognized 带帧句柄(报告出图用), 丢消息必须把帧还回池
        input_->setDiscardHook([this](Task& t) {
            if (t.payload.topic == "evt/yy-recognized") {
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
    if (topic == "cmd/inspection") {
        // 载荷带 tasks[] = YongYaoCodec 归一任务；缺 tasks[] 视为无效命令，直接忽略。
        if (t.payload.json && (*t.payload.json)["tasks"].isArray()) {
            beginBatch(*t.payload.json);       // 折成 N 条 Route 并整条下发, 立即返回
        }
    } else if (topic == "cmd/inspection-stop") {
        requestStop();                         // 停止: 推进到下一步时中止(不阻塞等待)
    } else if (topic == "evt/yy-captured") {
        onCaptured(t);                         // 采集单元回流: 帧 -> 投推理 / 失败跳过
    } else if (topic == "evt/yy-recognized") {
        onRecognized(t);                       // 推理单元回流: 判定 -> 上报 -> 推下一步
    }
}

// ==================================================================
//  永耀巡检: Route 驱动(编排者投一条路线就返回; 采图单元按 waypoint 顺序执行)
//
//  事件载荷约定(JSON):
//    cmd/yy-run       {routeId, taskId, channel, presets[{presetSn,busId,name}]}  编排者 -> 采图
//    evt/yy-captured  {routeId,presetSn,busId,name,channel,ok,clarity,attempts,dx,dy}
//                     + bytes=FrameHandle                                      采图 -> 编排者
//    cmd/yy-infer     {routeId,presetSn,busId,name,channel,dx,dy} + bytes=FrameHandle
//                                                                              编排者 -> 推理
//    evt/yy-recognized{routeId,presetSn,busId,name,channel,dx,dy,recs[...]}     推理 -> 编排者
//  作废规则: routeId 不在当前 routes_ 里即陈旧 -> 有帧则 release, 不判定不上报。
// ==================================================================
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
    calibrations_[std::to_string(channel) + ":" + std::to_string(busId)] = c;
}

void InspectionOrchestrator::setChannelMap(const std::string& businessChannel, int localChannel) {
    channelMap_[businessChannel] = localChannel;
}

// 数字/字符串统一取整数(归一后的 presetBusId 是字符串)
static int jsonInt(const Json& v, int def = 0) {
    if (v.type() == Json::Type::STRING) { try { return std::stoi(v.asString("")); } catch (...) { return def; } }
    return static_cast<int>(v.asInt(def));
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
            //   归并放这里而不是靠下发顺序相邻, 保证平台乱序下发也不会重复采图。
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
    q.payload.topic = "cmd/yy-run";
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
    q.payload.topic = "cmd/yy-infer";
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
        ev.payload.topic = "evt/inspection-report";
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

// ==================================================================
//  预置位抓拍时序: goto 经控制服务, snapshot 走设备能力
// ==================================================================
void PresetCapturer::attach(IPresetCamera* cam, IDeviceControlService* ctl, DeviceId cameraId,
                            FrameBlockPool* pool, const HikConfig& cfg,
                            IOffsetEstimator* offset,
                            IClarityEstimator* clarity) {
    cam_ = cam; ctl_ = ctl; cameraId_ = cameraId; pool_ = pool; cfg_ = cfg;
    offset_ = offset;
    clarity_ = clarity;
}

CaptureOutcome PresetCapturer::capturePreset(int channel, int presetSn,
                                             const std::string& standardImagePath) {
    // 结果行(耗时/清晰度/尝试次数/偏移)在采图内部收口: 每次重拍的代价只有这里清楚;
    //   调用方 doRun 只保留"路线级"进度行, 主干不再为日志留临时变量。
    CaptureOutcome oc;
    const auto t0 = std::chrono::steady_clock::now();
    auto logResult = [&](bool ok) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - t0).count();
        if (ok) {
            logx::info("capture", "preset %d: ok clarity=%.0f attempts=%d dx=%.2f dy=%.2f (%lldms)",
                       presetSn, static_cast<double>(oc.meta.clarity),
                       static_cast<int>(oc.meta.attempts),
                       static_cast<double>(oc.meta.dx), static_cast<double>(oc.meta.dy),
                       static_cast<long long>(ms));
        } else {
            logx::warn("capture", "preset %d: FAILED (no frame) after %d attempt(s) (%lldms)",
                       presetSn, static_cast<int>(oc.meta.attempts), static_cast<long long>(ms));
        }
    };
    if (!cam_ || !ctl_) { logResult(false); return oc; }
    Json a = Json::object();
    a["action"] = Json("gotoPreset");
    a["channel"] = Json(static_cast<std::int64_t>(channel));
    a["presetSn"] = Json(static_cast<std::int64_t>(presetSn));
    if (ctl_->control(cameraId_, "gotoPreset", makeJson(std::move(a))) != 0) {
        logResult(false);
        return oc;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.dwellMs));

    for (int attempt = 1; attempt <= cfg_.maxRetries; ++attempt) {
        oc.meta.attempts = attempt;
        FrameHandle fh;
        if (!cam_->snapshot(channel, cfg_.captureWidth, cfg_.captureHeight, oc.meta, fh)) {
            continue;
        }
        // 清晰度: 真机设备侧拿不到, 由 vision 层按 Python get_img_clarity 口径补算
        //   (灰度 -> 四边各去 20% -> Laplacian(CV_64F).var())，门限仍是 cfg.clarityThreshold。
        if (clarity_ && pool_ && cfg_.clarityThreshold > 0.f) {
            float score = oc.meta.clarity;
            if (clarity_->estimate(fh, *pool_, score)) oc.meta.clarity = score;
        }
        // 同 Python: 第 maxRetries 次仍糊也照用（不丢点），只在中间轮次重拍。
        if (oc.meta.clarity >= cfg_.clarityThreshold || attempt == cfg_.maxRetries) {
            // 标准图 ECC 偏移：抓到清晰帧后算一次，写回 meta 供 judge 扣减。
            if (offset_ && !standardImagePath.empty()) {
                float dx = 0.f, dy = 0.f;
                if (offset_->estimate(fh, *pool_, standardImagePath, dx, dy)) {
                    oc.meta.dx = dx;
                    oc.meta.dy = dy;
                } else {
                    oc.meta.dx = 0.f;      // 偏移失败不阻断采图，退化为零偏移
                    oc.meta.dy = 0.f;
                }
            }
            oc.frame = fh;
            oc.ok = true;
            ++captured_;
            if (oc.meta.clarity < cfg_.clarityThreshold)
                logx::warn("capture", "preset %d last attempt clarity %.0f < %.0f, use anyway (same as python)",
                           presetSn, static_cast<double>(oc.meta.clarity),
                           static_cast<double>(cfg_.clarityThreshold));
            logResult(true);
            return oc;
        }
        if (pool_) pool_->release(fh);                            // 模糊帧归池, 再拍
    }
    logResult(false);
    return oc;
}

bool PresetCapturer::goHome(int channel) {
    if (!ctl_) return false;
    Json a = Json::object();
    a["action"] = Json("gotoPreset");
    a["channel"] = Json(static_cast<std::int64_t>(channel));
    a["presetSn"] = Json(1);
    return ctl_->control(cameraId_, "gotoPreset", makeJson(std::move(a))) == 0;
}

// ==================================================================
//  永耀采图单元: "动+看"的执行者(goto -> 驻留 -> 抓图 -> 清晰度重试 -> 帧入池)
// ==================================================================
void YyCaptureUnit::attach(DeviceManager* devices, IDeviceControlService* ctl, DeviceId cameraId,
                           FrameBlockPool* pool, const HikConfig& cfg,
                           InspectionOrchestrator* orch,
                           IOffsetEstimator* offset,
                           IClarityEstimator* clarity) {
    orch_ = orch;
    pool_ = pool;
    IPresetCamera* cam = nullptr;
    if (devices) cam = dynamic_cast<IPresetCamera*>(devices->find(cameraId));
    if (!cam) logx::warn("capture", "device %llu has no preset camera capability",
                         static_cast<unsigned long long>(cameraId));
    capturer_.attach(cam, ctl, cameraId, pool, cfg, offset, clarity);
}

void YyCaptureUnit::handleNow(Task& t) {
    if (t.payload.topic != "cmd/yy-run" || !t.payload.json) return;
    const std::uint32_t e = static_cast<std::uint32_t>(t.payload.json->at("epoch").asInt(0));
    if (e < epoch_.load()) return;      // 队列里残留的旧 Route(已被新任务/停止作废)
    abortReq_.store(false);             // 新路线开始: 清掉上一任务遗留的中止标志
    doRun(*t.payload.json);
}

// "bus 2..13" / "bus 17..28 + 122..127": 组内 busId 常不连续(preset4 = 17..28 + 122..127),
//   逐段压缩比 "bus 17..127" 更不容易被读成 111 个点; 空组给 "bus -"。
static std::string pointsSpan(Json& points) {
    const std::size_t n = points.size();
    if (n == 0) return "bus -";
    std::string out = "bus ";
    std::size_t segStart = 0;
    bool firstSeg = true;
    for (std::size_t i = 1; i <= n; ++i) {
        bool segEnd = (i == n);
        if (!segEnd) {
            const std::int64_t cur  = points[i].at("busId").asInt(0);
            const std::int64_t prev = points[i - 1].at("busId").asInt(0);
            segEnd = (cur != prev + 1);
        }
        if (!segEnd) continue;
        const std::int64_t lo = points[segStart].at("busId").asInt(0);
        const std::int64_t hi = points[i - 1].at("busId").asInt(0);
        char buf[48];
        if (lo == hi) std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(lo));
        else std::snprintf(buf, sizeof(buf), "%lld..%lld",
                           static_cast<long long>(lo), static_cast<long long>(hi));
        if (!firstSeg) out += " + ";
        out += buf;
        firstSeg = false;
        segStart = i;
    }
    return out;
}

// 一帧的移交只有一次机会: 句柄随 evt/yy-captured 转交编排者, 队列满则当场归池。
//   不带 points: 点表留在编排者自己的 ChannelRoute 里, 这条事件只描述"哪个位、拍成没、偏多少"。
static void emitCaptured(InspectionOrchestrator* orch, FrameBlockPool* pool,
                         const std::string& routeId, int ch, int sn,
                         const CaptureOutcome& out) {
    Task ev;
    ev.type = MsgType::EVENT;
    ev.payload.topic = "evt/yy-captured";
    Json r = Json::object();
    r["routeId"]  = Json(routeId);
    r["presetSn"] = Json(static_cast<std::int64_t>(sn));
    r["channel"]  = Json(static_cast<std::int64_t>(ch));
    r["ok"]       = Json(out.ok);
    r["clarity"]  = Json(static_cast<double>(out.meta.clarity));
    r["attempts"] = Json(static_cast<std::int64_t>(out.meta.attempts));
    r["dx"]       = Json(static_cast<double>(out.meta.dx));
    r["dy"]       = Json(static_cast<double>(out.meta.dy));
    ev.payload.json = makeJson(std::move(r));
    if (out.ok) packHandle(ev, out.frame);
    const int posted = orch ? orch->post(ev) : -1;
    if (posted != 0 && out.ok && pool) pool->release(out.frame);   // 队列满/无编排者: 归还句柄
}

void YyCaptureUnit::doRun(Json& p) {
    const std::string routeId = p.at("routeId").asString("");
    const int ch = static_cast<int>(p.at("channel").asInt(1));
    Json& presets = p["presets"];

    // 整条路线在本线程顺序执行; 每个物理预置位之间检查中止标志(编排者跨线程直接置位)。
    // groups 已由编排者按 presetSn 归并: 一个 group = 一次 goto/抓图/ECC/推理,
    //   其下 points 是该物理位要判定的业务点(1~18 个)。一帧只服务一次推理, 无需按点数 retain。
    // i 声明在循环外: 中止时它就是已处理的组数, 收口日志不必再养一个计数器。
    std::size_t i = 0, served = 0;
    for (; i < presets.size(); ++i) {
        if (abortReq_.load()) break;
        Json& g = presets[i];
        const int sn = static_cast<int>(g.at("presetSn").asInt());
        const std::size_t nPts = static_cast<std::size_t>(g["points"].size());

        // 进度行: 采图是整条流程最慢的一段(秒级), 没有这行就只能等 route 收口才知道卡在哪
        logx::info("capture", "(%zu/%zu) preset %d: %zu point(s) %s, goto/snapshot...",
                   i + 1, presets.size(), sn, nPts, pointsSpan(g["points"]).c_str());
        served += nPts;

        const auto out = capturer_.capturePreset(ch, sn, g.at("standardImg").asString(""));
        if (out.ok) ++captured_;
        emitCaptured(orch_, pool_, routeId, ch, sn, out);
    }
    logx::info("capture", "route %s: %zu preset(s) -> service %zu point(s)",
               routeId.c_str(), i, served);

    // 跑完/中止都回 1 号预置位(由本单元执行, 不占编排者线程)
    capturer_.goHome(ch);
}

// ==================================================================
//  永耀推理单元: IInspector 的唯一调用者(仿真 Mock / 真机 RKNN)
// ==================================================================
void YyInferUnit::init(RuntimeManager& rt) {
    WorkerUnitBase::init(rt);
    if (input_) {
        input_->setDiscardHook([this](Task& t) {
            if (t.payload.topic == "cmd/yy-infer") {
                const FrameHandle h = unpackHandle(t);
                if (h && pool_) pool_->release(h);
            }
        });
    }
}

void YyInferUnit::attach(FrameBlockPool* pool, IInspector* insp, InspectionOrchestrator* orch) {
    pool_      = pool;
    inspector_ = insp;
    orch_      = orch;
}

void YyInferUnit::handleNow(Task& t) {
    if (t.payload.topic != "cmd/yy-infer" || !t.payload.json) return;
    Json& p = *t.payload.json;
    const std::string routeId = p.at("routeId").asString("");
    const int sn    = static_cast<int>(p.at("presetSn").asInt());
    const int ch    = static_cast<int>(p.at("channel").asInt(1));
    const float dx  = static_cast<float>(p.at("dx").asNumber());
    const float dy  = static_cast<float>(p.at("dy").asNumber());
    const FrameHandle fh = unpackHandle(t);

    std::vector<YyRecognition> recs;
    if (inspector_ && pool_ && fh) inspector_->recognize(ch, sn, fh, *pool_, recs);
    // 帧不在这里归还: 报告要画框出图, 句柄随 evt/yy-recognized 转交编排者, 由它统一 release。

    // 识别框保持原始(抓图域)坐标: 偏移只在 judge 里扣一次, 避免双重平移
    Task ev;
    ev.type = MsgType::EVENT;
    ev.payload.topic = "evt/yy-recognized";
    Json r = Json::object();
    r["routeId"]  = Json(routeId);
    r["presetSn"] = Json(static_cast<std::int64_t>(sn));
    r["channel"]  = Json(static_cast<std::int64_t>(ch));
    r["dx"]       = Json(static_cast<double>(dx));
    r["dy"]       = Json(static_cast<double>(dy));
    // 不带 points: 编排者按 presetSn 从自己的路线里取点表, 这里只回"识别出了什么"。
    Json arr = Json::array();
    for (const auto& rec : recs) {
        Json o = Json::object();
        o["cls"]   = Json(rec.cls);
        o["score"] = Json(static_cast<double>(rec.score));
        o["x1"]    = Json(static_cast<double>(rec.x1));
        o["y1"]    = Json(static_cast<double>(rec.y1));
        o["x2"]    = Json(static_cast<double>(rec.x2));
        o["y2"]    = Json(static_cast<double>(rec.y2));
        o["angle"] = Json(static_cast<double>(rec.angle));
        arr.push_back(o);
    }
    r["recs"] = arr;
    ev.payload.json = makeJson(std::move(r));
    if (fh) packHandle(ev, fh);                   // 帧所有权转移给编排者(出图后释放)
    if (orch_) {
        const int posted = orch_->post(ev);
        if (posted != 0 && fh && pool_) pool_->release(fh);   // 编排者队列满: 自己归还
    } else if (fh && pool_) {
        pool_->release(fh);
    }
}

// ==================================================================
//  帧预处理 / 后处理
// ==================================================================
bool FramePreprocessor::run(const FrameHandle& in, FrameHandle& out, IPlatformHal* hal, FrameBlockPool& pool) {
    if (!hal) return false;
    // RGA: 缩放/格式转换, 产出新的 out 槽(演示不改变尺寸参数, 生产传目标宽高)
    return hal->rgaTransform(in, 0, 0, out, pool) == 0 && static_cast<bool>(out);
}
void FramePostprocessor::annotate(const FrameHandle&, const Detection&) {
    // 生产: 用 Cairo/RGA 把框画到帧上(demo 省略, 保持零拷贝帧不被破坏)
}
void FramePostprocessor::slice(const FrameHandle& roi, ByteBuffer& out) {
    (void)roi;
    out.data.clear();                          // 生产: 按检测框裁 ROI 编码 JPEG
}

// ==================================================================
//  StreamService(取帧 -> 预处理 -> 送检)
// ==================================================================
void StreamService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
void StreamService::attach(IFrameSource* src, FrameBlockPool* pool, IPlatformHal* hal, DetectUnit* detect) {
    src_ = src; pool_ = pool; hal_ = hal; detect_ = detect;
}
bool StreamService::requestCapture(DeviceId dev, int frames) {
    device_ = dev;
    Task t; t.type = MsgType::COMMAND; t.payload.topic = "stream/capture";
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["frames"] = Json(static_cast<std::int64_t>(frames));
    t.payload.json = makeJson(std::move(j));
    return post(t) == 0;                        // 投进自身队列, 由本单元线程处理
}
void StreamService::handleNow(Task& t) {
    if (t.payload.topic != "stream/capture" || !src_ || !pool_ || !detect_) return;
    const int frames = t.payload.json ? static_cast<int>((*t.payload.json)["frames"].asInt(1)) : 1;
    for (int i = 0; i < frames; ++i) {
        FrameHandle raw;
        if (!src_->grab(raw, 0)) break;         // 池空则丢弃本轮(背压, 硬规约#5)
        // 预处理: RGA 产出新的 proc 槽
        FrameHandle proc;
        const bool ok = pre_.run(raw, proc, hal_, *pool_);
        pool_->release(raw);                     // raw 已被 proc 取代 -> 归还(refs0 回池)
        if (!ok) continue;
        // 交给检测: retain 后入队, 再 release 本地句柄 —— 净效果队列里持 1 个引用
        pool_->retain(proc);
        Task d; d.type = MsgType::EVENT; d.payload.topic = "detect/frame";
        packHandle(d, proc);
        detect_->post(d);
        pool_->release(proc);                    // 本地不再持有, 所有权已移交给检测队列
        ++pumped_;
    }
}

// ==================================================================
//  RknnInferenceEngine + DetectUnit(多线程消费同一输入队列)
// ==================================================================
bool RknnInferenceEngine::load(const std::string& modelPath, int coreId) {
    model_ = modelPath; coreId_ = coreId; modelId_ = coreId + 100;   // 仿真: 用核号派生模型 id
    return true;
}
bool RknnInferenceEngine::infer(IPlatformHal* hal, const FrameHandle& in,
                                std::vector<Detection>& out, FrameBlockPool& pool) {
    if (!hal) return false;
    hal->npuRun(modelId_, in, out, pool);       // 前向 + NMS(仿真只读帧产假结果)
    return true;
}
void DetectUnit::init(RuntimeManager& rt) {
    WorkerUnitBase::init(rt);                   // 建输入队列(供多 worker 共同 waitPop)
    // S-3(RK3588 适配): 不在此预建固定数量引擎。
    //   旧写法按 profile_.thread.initThreads new N 个 engine, 但 init 早于 start(),
    //   运行期真实线程数与预建数一旦不一致, 多个线程就会摸到同一 RKNN context -> NPU 上串扰/崩溃。
    //   改由 handleNow 里每个工作线程 lazily 建自己的专属上下文(见下), 引擎数天然 == 活跃线程数。
}
void DetectUnit::attach(FrameBlockPool* pool, IPlatformHal* hal, InspectionOrchestrator* orch, DeviceId dev) {
    pool_ = pool; hal_ = hal; orch_ = orch; device_ = dev;
    // 探测本机 NPU 核数(绑核轮询用); 无 HAL 或异常值兜底为 1。
    coreCount_ = hal ? hal->npuCoreCount() : 1;
    if (coreCount_ < 1) coreCount_ = 1;
    // S-2: 接线背压丢帧钩子 —— detect 输入队列满而按 DropPolicy 静默丢弃某帧任务时,
    //   必须归还该任务持有的帧槽引用, 否则帧池被漏光的引用耗尽, 最终 grab 恒失败(全链路卡死)。
    if (input_) {
        FrameBlockPool* p = pool_;
        input_->setDiscardHook([p](Task& t) {
            if (!p) return;
            const FrameHandle h = unpackHandle(t);
            if (h) p->release(h);            // 仅 detect/frame 带有效句柄; 其它 topic 句柄为空, 跳过
        });
    }
}
int DetectUnit::start() {
    // 唯一天生多线程单元: 按画像 initThreads 起 N 个消费者并行从同一队列取帧
    return WorkerUnitBase::start();
}
void DetectUnit::handleNow(Task& t) {
    if (t.payload.topic != "detect/frame" || !pool_) return;
    FrameHandle h = unpackHandle(t);
    // S-3: 每个工作线程首次进入时 lazily 建一个专属 RKNN 上下文(thread_local), 线程结束自动析构。
    //   核号用原子游标对 coreCount_ 取模轮询分配; 线程数多于核数时多余线程时分复用同一核,
    //   但各自持有独立 context, 绝不共享(避免 RKNN 多线程共用 context 的串扰)。
    thread_local std::unique_ptr<RknnInferenceEngine> eng;
    if (!eng) {
        const std::size_t c = coreCursor_.fetch_add(1, std::memory_order_relaxed)
                              % static_cast<std::size_t>(coreCount_);
        eng = std::make_unique<RknnInferenceEngine>();
        eng->load(modelPath_, static_cast<int>(c));   // 绑定第 c 个 NPU 核
    }
    std::vector<Detection> dets;
    eng->infer(hal_, h, dets, *pool_);
    pool_->release(h);                          // 推理读完 -> 归还本帧(若无人共享则回池)
    for (auto& d : dets) {
        Task r; r.payload.topic = "evt/detect";
        packDetection(r, device_, d);
        if (orch_) orch_->post(r);              // 结果回流编排者(经其输入队列, 线程安全)
        detections_.fetch_add(1);
    }
}
void DetectUnit::detect(const FrameHandle& h, std::vector<Detection>& out) {
    if (!pool_) return;
    // 旁路同步检测(非流水线, 低频复核): 用一把锁串行化独占 bypass_ 上下文, 与多线程流水线的
    //   thread_local 引擎互不干扰, 同样保证"一个 context 同一时刻只被一个线程用"。
    std::lock_guard<std::mutex> g(bypassMtx_);
    if (!bypass_) {
        bypass_ = std::make_unique<RknnInferenceEngine>();
        bypass_->load(modelPath_, 0);           // 固定绑 0 核(不参与流水线竞争)
    }
    bypass_->infer(hal_, h, out, *pool_);
    pool_->release(h);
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