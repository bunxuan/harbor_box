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
#include <ctime>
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

    // —— 整组都是截图点(algo 只有 Snapshot): 不推理, 抓完这一帧直接上报 ——
    //   判据看整组而不是单点: 组里只要有一个真算法点, 还是得走一次推理,
    //   截图点届时在 onRecognized 里被跳过判定即可。
    bool allSnapshot = !grp->points.empty();
    for (const auto& pt : grp->points) {
        if (!pt.snapshotOnly) { allSnapshot = false; break; }
    }
    if (allSnapshot) {
        std::string plainB64;
        if (imageEncoder_ && fh && framePool_)
            imageEncoder_->encode(fh, *framePool_, false, 0.f, 0.f, 0.f, 0.f,
                                  std::string(), plainB64);
        uploadSnapshotFrame(fh, st->route.localChannel, sn, st->route.imageUpload);   // 一张图 = 一次上传
        for (const auto& pt : grp->points) emitSnapshotPoint(*st, sn, pt, plainB64);
        if (fh && framePool_) framePool_->release(fh);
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
    auto plainImage = [&]() -> const std::string& {
        if (!plainDone) {
            plainDone = true;
            if (imageEncoder_ && fh && framePool_)
                imageEncoder_->encode(fh, *framePool_, false, 0.f, 0.f, 0.f, 0.f,
                                      std::string(), plainB64);
        }
        return plainB64;
    };

    bool uploaded = false;      // 同一预置位只传一张图(混合 algo 时截图点也只一个)
    for (std::size_t k = 0; k < pts.size(); ++k) {
        // 截图点: 本组还有别的算法点, 推理照跑了一次, 但这一条不判定, 直接挂整帧原图。
        if (pts[k].snapshotOnly) {
            if (!uploaded) { uploaded = true; uploadSnapshotFrame(fh, ch, sn, st->route.imageUpload); }
            emitSnapshotPoint(*st, sn, pts[k], plainImage());
            continue;
        }

        const int bus = pts[k].busId;
        const std::string name = pts[k].name;   // beginBatch 已兜底成 "预置位<bus>"

        auto it = calibrations_.find(std::to_string(ch) + ":" + std::to_string(bus));
        if (it == calibrations_.end()) {
            logx::warn("", "[preset %d/bus %d] recognized but no calibration -> skipped", sn, bus);
            ++st->skipped;
            continue;
        }
        const YyJudgeResult r = judge_.judge(recs, it->second,
                                             static_cast<float>(dx), static_cast<float>(dy));

        // —— 静默检测双阈值分流（两个条件各自独立判断，都取 >=）——
        //   未检出/未匹配(detected=false): 不参与阈值，照旧上报永耀（“未检测到/未匹配”结论不能丢，否则平台会少点）；
        //   检出(detected=true, confidence=命中框 score):
        //     >= 高阈值: 照常上报永耀(alarm_upload)，同时 >= 低阈值也会传给我们自己的 silent 服务；
        //     [低阈值, 高阈值): 只传 silent 服务(/silent/upload，带图+result_text+confidence)；
        //     < 低阈值: 两边都不发，直接丢弃。
        const bool toPlatform = !r.detected || (r.confidence >= confidenceHigh_);
        const bool toOurs     = r.detected && (r.confidence >= confidenceLow_);

        // —— 报告配图(同 Python: 整帧标注图, 不是 ROI 切片) ——
        //   命中: 画命中框 + 判决文案; 未命中: 整帧原图(Python assemble_failure_report 同口径)
        //   只有真的要上报永耀时才需要编 base64 图。
        std::string imgB64;
        if (toPlatform && imageEncoder_ && fh && framePool_) {
            if (r.hasBox) {
                imageEncoder_->encode(fh, *framePool_, true, r.bx1, r.by1, r.bx2, r.by2,
                                      r.alarmDesc, imgB64);
            } else {
                imgB64 = plainImage();
            }
        }

        ++st->judged;
        ++processedCount_;

        if (toPlatform) {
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
            logx::info("", "[preset %d/bus %d] judged: %s conf=%.2f -> reported (%zu/%zu) img=%zuB",
                       sn, bus, r.alarmType.c_str(), static_cast<double>(r.confidence),
                       st->judged, st->route.pointTotal, imgB64.size());
        }

        if (toOurs) {
            // result_text: 文案优先，退回读数，再退回 alarm_type（服务端不接受空串）
            const std::string text = !r.alarmDesc.empty() ? r.alarmDesc
                                   : (!r.alarmValue.empty() ? r.alarmValue : r.alarmType);
            uploadSilentResult(fh, ch, sn, text, r.confidence);
        }

        if (!toPlatform && !toOurs) {
            logx::info("", "[preset %d/bus %d] judged: %s conf=%.2f < low(%.2f) -> dropped",
                       sn, bus, r.alarmType.c_str(), static_cast<double>(r.confidence),
                       static_cast<double>(confidenceLow_));
        }
    }

    releaseFrame();                                    // 该预置位所有业务点判完, 帧归池
    markDone(routeId);
}

namespace {
// 取帧的 JPEG 字节与抓图时刻，构好一份上传请求的公共字段；失败返回 false。
//   采集时间取帧自己的 tsMs(设备抓图时刻)，不是上报时刻。
bool prepareFrameUpload(FrameBlockPool* pool, const FrameHandle& fh, int channel, int presetSn,
                        ImageUploadRequest& req) {
    if (!pool || !fh) return false;
    FrameMeta fm;
    if (!pool->getMeta(fh, fm) || fm.bytesUsed == 0) return false;
    const void* p = pool->map(fh);
    if (!p) return false;

    const std::time_t sec = static_cast<std::time_t>(fm.tsMs / 1000);
    std::tm tmv{};
#ifdef _WIN32
    localtime_s(&tmv, &sec);
#else
    localtime_r(&sec, &tmv);
#endif
    char ts[32] = {0};
    std::strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tmv);

    req.jpeg        = static_cast<const std::uint8_t*>(p);
    req.len         = fm.bytesUsed;
    req.channel     = std::to_string(channel);
    req.presetSn    = presetSn;
    req.captureTime = ts;
    return true;
}
} // namespace

// 上传整帧 JPEG 到巡检图片归档(inspection/upload)：图片走 multipart 的 image 字段。
//   失败只记日志：传图是旁路，不该把一次成功的巡检变成失败。
void InspectionOrchestrator::uploadSnapshotFrame(const FrameHandle& fh, int channel, int presetSn,
                                                 const std::string& url) {
    if (!uploader_ || url.empty()) return;               // 没有出口就不发
    ImageUploadRequest req;
    if (!prepareFrameUpload(framePool_, fh, channel, presetSn, req)) return;
    req.url  = url;
    req.kind = ImageUploadKind::INSPECTION;
    const int code = uploader_->upload(req);
    if (code >= 200 && code < 300) {
        logx::info("", "[preset %d] snapshot uploaded (ch=%d, %zu bytes) http=%d",
                   presetSn, channel, req.len, code);
    } else {
        logx::warn("", "[preset %d] snapshot upload FAILED http=%d (ch=%d, %zu bytes)",
                   presetSn, code, channel, req.len);
    }
}

// 静默检测结果上传(silent/upload)：置信度 >= 低阈值的检出结果传给我们自己的检测服务。
//   带原图 + result_text + confidence；出口固定用 config 的 silent_upload_url。
void InspectionOrchestrator::uploadSilentResult(const FrameHandle& fh, int channel, int presetSn,
                                                const std::string& resultText, float confidence) {
    if (!uploader_ || silentUploadUrl_.empty()) return;
    if (resultText.empty()) return;                      // 服务端校验 result_text 非空
    ImageUploadRequest req;
    if (!prepareFrameUpload(framePool_, fh, channel, presetSn, req)) return;
    req.url        = silentUploadUrl_;
    req.kind       = ImageUploadKind::SILENT;
    req.resultText = resultText;
    req.confidence = static_cast<double>(confidence);
    const int code = uploader_->upload(req);
    if (code >= 200 && code < 300) {
        logx::info("", "[preset %d] silent uploaded (ch=%d, conf=%.2f, %zu bytes) http=%d",
                   presetSn, channel, static_cast<double>(confidence), req.len, code);
    } else {
        logx::warn("", "[preset %d] silent upload FAILED http=%d (ch=%d, conf=%.2f, %zu bytes)",
                   presetSn, code, channel, static_cast<double>(confidence), req.len);
    }
}

// 截图点的上报：没有标定、没有识别，只把这一帧原图挂上去。
//   报告字段与普通点同形，alarm_type 用 "Snapshot" 让平台能区分"这是图、不是结论"。
void InspectionOrchestrator::emitSnapshotPoint(RouteContext& st, int sn,
                                               const ChannelPoint& pt,
                                               const std::string& plainB64) {
    YyJudgeResult r;
    r.matched    = true;      // 抓图失败在 onCaptured 已按 skipped 计, 走到这里就是拍到了
    r.alarmType  = "Snapshot";
    r.alarmValue = "";
    r.alarmDesc  = "";

    ++st.judged;
    ++processedCount_;

    // 采集线(/snapshot_task_config)只传图, 不发判定报告：
    //   这条线本来就没有结论可报, 硬发一条 alarm_type=Snapshot 只会让平台当成未知类型。
    if (st.route.captureOnly) {
        logx::info("", "[preset %d] snapshot -> uploaded (%zu/%zu)",
                   sn, st.judged, st.route.pointTotal);
        return;
    }

    ++reportCount_;

    const auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    JsonPtr rep = assembleYyReport(st.route.taskName, st.route.sipId, st.route.channel,
                                   pt.name, sn, pt.busId, 0,
                                   static_cast<int>(st.judged),
                                   static_cast<int>(st.route.pointTotal), r, nowMs, plainB64);
    Message ev;
    ev.type = MsgType::EVENT;
    ev.origin = ProtocolId::MQTT;
    ev.payload.topic = topics::kEvtInspectionReport;
    ev.payload.json = rep;
    ev.egressUrl   = st.route.alarmUpload;
    ev.egressToken = reportToken_;
    if (bus_) bus_->publish(ev);
    logx::info("", "[preset %d] snapshot -> reported (%zu/%zu) img=%zuB",
               sn, st.judged, st.route.pointTotal, plainB64.size());
}

} // namespace iotbox
