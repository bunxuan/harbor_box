// business.cpp — L2 业务层实现：句柄打包 / 编排状态机 / 流媒体取帧 / 多线程检测 / 设备控制
#include "iotbox/business/business.h"
#include "iotbox/vision/offset_estimator.h"
#include "iotbox/data/data.h"     // StorageUnit 的 post 在编排联动里被调用, 需要其完整定义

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
//  PresetManager / StreamParamManager / PolicyEngine
// ==================================================================
void PresetManager::setPreset(DeviceId d, const Preset& p) { table_[d].push_back(p); }
const Preset* PresetManager::find(DeviceId d, const std::string& id) const {
    auto it = table_.find(d);
    if (it == table_.end()) return nullptr;
    for (const auto& p : it->second) if (p.id == id) return &p;
    return nullptr;
}
bool PresetManager::gotoPreset(DeviceId, const std::string&) {
    // 真正的下发由编排者经 DeviceControlService 完成(此处仅表示"预置位存在")
    return true;
}

// —— 候选预置位：自动对齐的产物只能落在这里，进不了正式表 ——
std::string PresetManager::addDraft(DeviceId cam, const Preset& p) {
    auto& v = table_[cam];

    // 同一机位重复产出的候选复用已有 id：否则每跑一次对齐就多一条，候选表很快没法看
    for (const auto& e : v) {
        if (e.status == PresetStatus::DRAFT && e.name == p.name &&
            std::fabs(e.pan - p.pan) < 0.5 &&
            std::fabs(e.tilt - p.tilt) < 0.5 &&
            std::fabs(e.zoom - p.zoom) < 0.05) {
            return e.id;
        }
    }

    Preset np = p;
    np.status = PresetStatus::DRAFT;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "draft-%s-%zu", p.name.c_str(), v.size() + 1);
    np.id = buf;
    v.push_back(np);
    return np.id;
}

bool PresetManager::confirm(DeviceId cam, const std::string& id) {
    auto it = table_.find(cam);
    if (it == table_.end()) return false;
    for (auto& e : it->second) {
        if (e.id == id) { e.status = PresetStatus::CONFIRMED; return true; }
    }
    return false;
}

std::size_t PresetManager::candidateCount(DeviceId cam) const {
    auto it = table_.find(cam);
    if (it == table_.end()) return 0;
    std::size_t n = 0;
    for (const auto& e : it->second) if (e.status == PresetStatus::DRAFT) ++n;
    return n;
}

bool StreamParamManager::configureSource(DeviceId, const JsonPtr&) { return true; }

void PolicyEngine::addRule(const std::string& label, float minScore) { rules_.push_back(Rule{label, minScore}); }
bool PolicyEngine::evaluate(const Detection& det) const {
    for (const auto& r : rules_)
        if (r.label == det.label && det.score >= r.minScore) return true;   // 类别匹配且达分
    return false;
}

// ==================================================================
//  InspectionOrchestrator(编排者)
// ==================================================================
void InspectionOrchestrator::init(RuntimeManager& rt) {
    rt_ = &rt;
    WorkerUnitBase::init(rt);                 // 建本单元输入队列
    // 默认策略: 检出 person 且置信度>=0.6 即告警(演示)
    if (policy_.ruleCount() == 0) policy_.addRule("person", 0.6f);
}
void InspectionOrchestrator::attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                                    StreamService* stream, DetectUnit* detect,
                                    DeviceControlService* control, StorageUnit* evStore) {
    rt_ = &rt; devices_ = dev; bus_ = bus;
    stream_ = stream; detect_ = detect; control_ = control; evStore_ = evStore;
}
void InspectionOrchestrator::submitTask(const InspectionTask& t) {
    pending_ = t;                              // 富结构暂存, 不入队序列化
    Task msg; msg.type = MsgType::COMMAND; msg.payload.topic = "cmd/inspection";
    post(msg);                                 // 触发: 投进编排者自身输入队列
}

void InspectionOrchestrator::handleNow(Task& t) {
    const std::string& topic = t.payload.topic;
    if (topic == "cmd/inspection") {
        // 按载荷形态分流: 带 tasks[] = YongYaoCodec 归一任务(协议巡检);
        //                 无载荷   = submitTask 富结构触发(Route/Waypoint + stream/detect 链)
        if (t.payload.json && (*t.payload.json)["tasks"].isArray()) {
            beginBatch(*t.payload.json);       // 折成 N 条 Route 并整条下发, 立即返回
        } else {
            runInspection(pending_);           // 原 Route/Waypoint 链(发号即返回)
        }
    } else if (topic == "cmd/inspection-stop") {
        requestStop();                         // 停止: 推进到下一步时中止(不阻塞等待)
    } else if (topic == "evt/yy-captured") {
        onCaptured(t);                         // 采集单元回流: 帧 -> 投推理 / 失败跳过
    } else if (topic == "evt/yy-recognized") {
        onRecognized(t);                       // 推理单元回流: 判定 -> 上报 -> 推下一步
    } else if (topic == "evt/detect") {
        onDetection(unpackDetection(t));       // 检测回流 -> 判定联动
    }
}
void InspectionOrchestrator::runInspection(const InspectionTask& t) {
    phase_ = InspPhase::MOVING;
    for (const auto& wp : t.route.waypoints) {
        // 1) 走到预置位: 查相机对应云台, 经控制服务串行下发 goto
        const Preset* p = presets_.find(wp.deviceId, wp.presetId);
        if (p) {
            const DeviceId ptz = presets_.ptzFor(wp.deviceId);
            if (control_ && ptz) control_->control(ptz, "goto", p->pan, p->tilt, p->zoom);
        }
        // 2) 设定取流参数
        streamParams_.configureSource(wp.deviceId, wp.focusParams);
        // 3) 请求取 wp.frames 帧送检(异步: 投进流媒体单元队列)
        phase_ = InspPhase::CAPTURING;
        if (stream_) stream_->requestCapture(wp.deviceId, wp.frames > 0 ? wp.frames : 1);
    }
    phase_ = InspPhase::DETECTING;             // 结果将以 evt/detect 异步回流到 onDetection
}
void InspectionOrchestrator::onDetection(const Detection& d) {
    if (!policy_.evaluate(d)) return;          // 未命中策略 -> 忽略
    ++alarmCount_;
    // 命中: 生成告警事件上总线(供上报/观察) + 落一条事件日志(供倒查)
    Event e; e.type = MsgType::EVENT; e.payload.topic = "evt/alarm";
    e.timestamp = static_cast<std::int64_t>(alarmCount_);
    e.payload.json = detectionToJson(d.device, d);
    if (bus_) bus_->publish(e);
    if (evStore_) {
        Task s = e; s.payload.topic = "store/write";   // 转成落盘任务投存储单元
        evStore_->post(s);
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
    abortRoutes();                                 // 新任务 = 最新覆盖: 旧路线立即作废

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
            ChannelPreset wp;
            wp.busId = bus;
            wp.name  = ps[k].at("presetName").asString("预置位" + std::to_string(bus));
            // 业务号 -> 设备侧预置位号: 标定表是唯一权威(busId != presetSn 时不至于转错位)
            const auto it = calibrations_.find(std::to_string(st.route.localChannel) + ":" + std::to_string(bus));
            wp.presetSn = (it == calibrations_.end() || it->second.presetSn <= 0) ? bus : it->second.presetSn;
            if (it != calibrations_.end() && !standardRoot_.empty()) {
                wp.standardImg = it->second.standardImg;
                if (!wp.standardImg.empty()) {
                    wp.standardImg = standardRoot_ +
                        ((standardRoot_.back() == '/') ? "" : "/") + wp.standardImg;
                }
            }
            st.route.presets.push_back(std::move(wp));
        }

        if (st.route.presets.empty()) continue;
        routes_.push_back(std::move(st));
    }

    if (routes_.empty()) {
        std::printf("[orchestrator] command %s has no executable preset\n", batchId_.c_str());
        return;
    }
    running_ = true;
    phase_ = InspPhase::MOVING;
    std::printf("[orchestrator] command %s: %zu channel route(s) dispatched\n",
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
        if (st) { st->skipped = st->route.presets.size(); st->done = true; }
        abortedCount_ += r.presets.size();
        std::printf("[orchestrator] route %s: no capture unit for channel %d\n",
                    r.taskId.c_str(), r.localChannel);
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
    for (const auto& wp : r.presets) {
        Json o = Json::object();
        o["presetSn"] = Json(wp.presetSn);
        o["busId"]    = Json(wp.busId);
        o["name"]     = Json(wp.name);
        o["standardImg"] = Json(wp.standardImg);
        run["presets"].push_back(o);
    }
    q.payload.json = makeJson(std::move(run));
    cap->post(q);                       // 整条路线一次入队; 单元内部逐 waypoint 执行
    return true;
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

    // —— 采图失败(3 次仍糊/抓图错): 跳过该预置位; 采图单元会继续下一个 ——
    if (!p.at("ok").asBool(false)) {
        std::printf("[p%d] capture abandoned (attempts=%d clarity=%.0f) -> skipped\n",
                    static_cast<int>(p.at("presetSn").asInt()),
                    static_cast<int>(p.at("attempts").asInt()),
                    static_cast<double>(p.at("clarity").asNumber()));
        ++st->skipped;
        markDone(routeId);
        return;
    }

    // —— 有帧: 投推理单元(帧所有权随消息转移, 推理完 release) ——
    Task q;
    q.type = MsgType::COMMAND;
    q.payload.topic = "cmd/yy-infer";
    Json ip = Json::object();
    ip["routeId"]  = Json(routeId);
    ip["presetSn"] = Json(static_cast<std::int64_t>(p.at("presetSn").asInt()));
    ip["busId"]    = Json(static_cast<std::int64_t>(p.at("busId").asInt()));
    ip["name"]     = Json(p.at("name").asString(""));
    ip["channel"]  = Json(static_cast<std::int64_t>(p.at("channel").asInt(st->route.localChannel)));
    ip["dx"]       = Json(static_cast<double>(p.at("dx").asNumber()));
    ip["dy"]       = Json(static_cast<double>(p.at("dy").asNumber()));
    q.payload.json = makeJson(std::move(ip));
    packHandle(q, fh);
    inferUnit_->post(q);
    phase_ = InspPhase::DETECTING;
}

void InspectionOrchestrator::onRecognized(Task& t) {
    std::lock_guard<std::recursive_mutex> g(mtx_);
    Json& p = *t.payload.json;
    const std::string routeId = p.at("routeId").asString("");
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!running_ || !st) return;                      // 已停止/已换任务 -> 丢弃, 不上报

    const int sn   = static_cast<int>(p.at("presetSn").asInt());
    const int bus  = static_cast<int>(p.at("busId").asInt(sn));
    const int ch   = static_cast<int>(p.at("channel").asInt(st->route.localChannel));
    const std::string name = p.at("name").asString("预置位" + std::to_string(bus));

    // —— 判定: 查标定表 -> judge(识别框不做平移, 偏移只由 judge 扣一次) ——
    auto it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(bus));
    if (it == calibrations_.end()) it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(sn));
    if (it == calibrations_.end()) {
        std::printf("[p%d] recognized but no calibration -> skipped\n", bus);
        ++st->skipped;
        markDone(routeId);
        return;
    }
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
    const double dx = p.at("dx").asNumber(), dy = p.at("dy").asNumber();
    const YyJudgeResult r = judge_.judge(recs, it->second,
                                         static_cast<float>(dx), static_cast<float>(dy));

    ++st->judged;
    ++processedCount_;
    ++reportCount_;

    // —— 上报: 归一报告 -> 总线 -> 装配根直通转 egress(带任务级 URL/token) ——
    const auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    JsonPtr rep = assembleYyReport(st->route.taskName, st->route.sipId, st->route.channel,
                                   name, sn, bus, it->second.type,
                                   static_cast<int>(st->judged),
                                   static_cast<int>(st->route.presets.size()), r, nowMs);
    Message ev;
    ev.type = MsgType::EVENT;
    ev.origin = ProtocolId::MQTT;
    ev.payload.topic = "evt/inspection-report";
    ev.payload.json = rep;
    ev.egressUrl   = st->route.alarmUpload;   // ★ 永耀报告必须 POST 到这里, 不能当 MQTT 发
    ev.egressToken = reportToken_;
    if (bus_) bus_->publish(ev);
    std::printf("[p%d] judged: %s -> reported (%zu/%zu)\n", bus, r.alarmType.c_str(),
                st->judged, st->route.presets.size());

    markDone(routeId);
}

void InspectionOrchestrator::markDone(const std::string& routeId) {
    RouteContext* st = nullptr;
    for (auto& s : routes_) if (s.route.taskId == routeId) { st = &s; break; }
    if (!st || st->done) return;
    if (st->judged + st->skipped < st->route.presets.size()) return;
    st->done = true;
    std::printf("[orchestrator] route %s done: judged %zu, skipped %zu, total %zu\n",
                routeId.c_str(), st->judged, st->skipped, st->route.presets.size());
    for (const auto& s : routes_) if (!s.done) return;   // 还有通道没跑完
    running_ = false;
    phase_ = InspPhase::DONE;
    std::printf("[orchestrator] command %s finished\n", batchId_.c_str());
}

void InspectionOrchestrator::abortRoutes() {
    // 停止/换任务: 代数 +1, 采图单元在 waypoint 边界退出, 队列里更老的 Route 直接作废
    ++epoch_;
    for (auto& kv : captureUnits_) if (kv.second) { kv.second->requestAbort(); kv.second->setEpoch(epoch_); }
    std::size_t remaining = 0;
    for (const auto& s : routes_) {
        const std::size_t left = s.route.presets.size() - s.judged - s.skipped;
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
                            IOffsetEstimator* offset) {
    cam_ = cam; ctl_ = ctl; cameraId_ = cameraId; pool_ = pool; cfg_ = cfg;
    offset_ = offset;
}

bool PresetCapturer::capturePreset(int channel, int presetSn, FrameHandle& out,
                                   YyCaptureMeta& meta,
                                   const std::string& standardImagePath) {
    if (!cam_ || !ctl_) return false;
    Json a = Json::object();
    a["action"] = Json("gotoPreset");
    a["channel"] = Json(static_cast<std::int64_t>(channel));
    a["presetSn"] = Json(static_cast<std::int64_t>(presetSn));
    if (ctl_->control(cameraId_, "gotoPreset", makeJson(std::move(a))) != 0) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.dwellMs));

    for (int attempt = 1; attempt <= cfg_.maxRetries; ++attempt) {
        meta.attempts = attempt;
        FrameHandle fh;
        if (!cam_->snapshot(channel, cfg_.captureWidth, cfg_.captureHeight, meta, fh)) {
            continue;
        }
        if (meta.clarity >= cfg_.clarityThreshold || attempt == cfg_.maxRetries) {
            if (meta.clarity < cfg_.clarityThreshold) {           // 最后一次仍不达标 -> 丢帧
                if (pool_) pool_->release(fh);
                return false;
            }
            // 标准图 ECC 偏移：抓到清晰帧后算一次，写回 meta 供 judge 扣减。
            if (offset_ && !standardImagePath.empty()) {
                float dx = 0.f, dy = 0.f;
                if (offset_->estimate(fh, *pool_, standardImagePath, dx, dy)) {
                    meta.dx = dx;
                    meta.dy = dy;
                } else {
                    meta.dx = 0.f;      // 偏移失败不阻断采图，退化为零偏移
                    meta.dy = 0.f;
                }
            }
            out = fh;
            ++captured_;
            return true;
        }
        if (pool_) pool_->release(fh);                            // 模糊帧归池, 再拍
    }
    return false;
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
                           IOffsetEstimator* offset) {
    orch_ = orch;
    pool_ = pool;
    IPresetCamera* cam = nullptr;
    if (devices) cam = dynamic_cast<IPresetCamera*>(devices->find(cameraId));
    if (!cam) std::printf("[capture] device %llu has no preset camera capability\n",
                          static_cast<unsigned long long>(cameraId));
    capturer_.attach(cam, ctl, cameraId, pool, cfg, offset);
}

void YyCaptureUnit::handleNow(Task& t) {
    if (t.payload.topic != "cmd/yy-run" || !t.payload.json) return;
    const std::uint32_t e = static_cast<std::uint32_t>(t.payload.json->at("epoch").asInt(0));
    if (e < epoch_.load()) return;      // 队列里残留的旧 Route(已被新任务/停止作废)
    abortReq_.store(false);             // 新路线开始: 清掉上一任务遗留的中止标志
    doRun(*t.payload.json);
}

void YyCaptureUnit::doRun(Json& p) {
    const std::string routeId = p.at("routeId").asString("");
    const int ch = static_cast<int>(p.at("channel").asInt(1));
    Json& presets = p["presets"];

    // 整条路线在本线程顺序执行; 每个物理预置位之间检查中止标志(编排者跨线程直接置位)。
    // 同一 presetSn 可能对应多个 preset_bus_id(生产 157 点只有 29 个物理位):
    // 只 goto/抓图一次, 再给每个业务点各回一条 evt/yy-captured(帧按点数 retain)。
    for (std::size_t i = 0; i < presets.size();) {
        if (abortReq_.load()) break;
        const int sn = static_cast<int>(presets[i].at("presetSn").asInt());
        const std::string standardImg = presets[i].at("standardImg").asString("");

        std::size_t j = i + 1;
        while (j < presets.size() &&
               static_cast<int>(presets[j].at("presetSn").asInt()) == sn) {
            ++j;
        }
        const std::size_t group = j - i;

        FrameHandle fh;
        YyCaptureMeta meta;
        const bool ok = capturer_.capturePreset(ch, sn, fh, meta, standardImg);
        if (ok) ++captured_;

        // 一个物理帧要服务 group 个业务点: 先补 group-1 个引用, 每个事件各持一份。
        if (ok && pool_ && group > 1) {
            for (std::size_t k = 1; k < group; ++k) pool_->retain(fh);
        }

        for (std::size_t k = 0; k < group; ++k) {
            const Json& pj = presets[i + k];
            const int bus = static_cast<int>(pj.at("busId").asInt(sn));
            const std::string name = pj.at("name").asString("预置位" + std::to_string(bus));

            Task ev;
            ev.type = MsgType::EVENT;
            ev.payload.topic = "evt/yy-captured";
            Json r = Json::object();
            r["routeId"]  = Json(routeId);
            r["presetSn"] = Json(static_cast<std::int64_t>(sn));
            r["busId"]    = Json(static_cast<std::int64_t>(bus));
            r["name"]     = Json(name);
            r["channel"]  = Json(static_cast<std::int64_t>(ch));
            r["ok"]       = Json(ok);
            r["clarity"]  = Json(static_cast<double>(meta.clarity));
            r["attempts"] = Json(static_cast<std::int64_t>(meta.attempts));
            r["dx"]       = Json(static_cast<double>(meta.dx));
            r["dy"]       = Json(static_cast<double>(meta.dy));
            ev.payload.json = makeJson(std::move(r));
            if (ok) packHandle(ev, fh);
            const int posted = orch_ ? orch_->post(ev) : -1;
            if (posted != 0 && ok && pool_) pool_->release(fh);   // 队列满/无编排者: 归还这一份引用
        }
        i = j;
    }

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
    const int bus   = static_cast<int>(p.at("busId").asInt(sn));
    const int ch    = static_cast<int>(p.at("channel").asInt(1));
    const std::string name = p.at("name").asString("");
    const float dx  = static_cast<float>(p.at("dx").asNumber());
    const float dy  = static_cast<float>(p.at("dy").asNumber());
    const FrameHandle fh = unpackHandle(t);

    std::vector<YyRecognition> recs;
    if (inspector_ && pool_ && fh) inspector_->recognize(ch, sn, fh, *pool_, recs);
    if (fh && pool_) pool_->release(fh);          // 帧用完归池(引用计数归零)

    // 识别框保持原始(抓图域)坐标: 偏移只在 judge 里扣一次, 避免双重平移
    Task ev;
    ev.type = MsgType::EVENT;
    ev.payload.topic = "evt/yy-recognized";
    Json r = Json::object();
    r["routeId"]  = Json(routeId);
    r["presetSn"] = Json(static_cast<std::int64_t>(sn));
    r["busId"]    = Json(static_cast<std::int64_t>(bus));
    r["name"]     = Json(name);
    r["channel"]  = Json(static_cast<std::int64_t>(ch));
    r["dx"]       = Json(static_cast<double>(dx));
    r["dy"]       = Json(static_cast<double>(dy));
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
    if (orch_) orch_->post(ev);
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
