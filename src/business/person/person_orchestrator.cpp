#include "iotbox/business/person/person_orchestrator.h"

#include "iotbox/core/json.h"
#include "iotbox/core/logx.h"
#include "iotbox/driver/driver.h"
#include "iotbox/presentation/presentation.h"
#include "iotbox/vision/image_codec.h"

#include <opencv2/imgcodecs.hpp>   // DEBUG_FRAME imread / NVR 字节 imdecode
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace iotbox {

namespace {

std::string nowString() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
    return buf;
}

// 把框画到整帧上(绿色 2px，与 Python draw_utility 同款)；不修改入参
cv::Mat drawBoxes(const cv::Mat& bgr, const std::vector<PersonDetection>& boxes) {
    cv::Mat out = bgr.clone();
    for (const PersonDetection& d : boxes) {
        cv::rectangle(out, cv::Point(static_cast<int>(d.x1), static_cast<int>(d.y1)),
                      cv::Point(static_cast<int>(d.x2), static_cast<int>(d.y2)),
                      cv::Scalar(0, 255, 0), 2);
    }
    return out;
}

// 一个告警的配图：整帧 + 指定框 -> JPEG q85 -> base64
std::string encodeFrame(const cv::Mat& bgr, const std::vector<PersonDetection>& boxes) {
    std::string b64;
    if (!jpegBase64(drawBoxes(bgr, boxes), 85, b64)) return std::string();
    return b64;
}

// 联调落图：每轮把带框整帧存成 jpg（原 person_lab 的 dump_dir 能力，并入本类）
bool dumpFrame(const std::string& dir, int channel, unsigned long seq,
               const cv::Mat& bgr, const std::vector<PersonDetection>& dets) {
    std::error_code ec;
    fs::create_directories(dir, ec);                 // 已存在/创建失败都不影响 imwrite 的返回值
    char name[96];
    std::snprintf(name, sizeof(name), "person_ch%d_%03lu.jpg", channel, seq);
    const std::string dst = (fs::path(dir) / name).string();
    return cv::imwrite(dst, drawBoxes(bgr, dets));
}

// 取一帧可喂模型的 BGR：DEBUG_FRAME 短路 -> NVR 抓图 -> 池内解码 -> 尺寸对齐。
// why 仅在失败时有意义（给日志用）；解码复用 vision 的 decodeFrameToBgr（认 JPEG/BGR/RGB + stride）。
bool acquireBgr(NvrDevice* dev, const PersonOptions& opt, int channel,
                cv::Mat& bgr, const char*& why) {
    const char* debugFrame = std::getenv("IOTBOX_PERSON_DEBUG_FRAME");
    if (debugFrame && *debugFrame) {          // 联调口子：生产不设置即不生效
        bgr = cv::imread(debugFrame, cv::IMREAD_COLOR);
        why = "debug frame decode failed";
        return !bgr.empty();
    }
    if (!dev) { why = "no nvr device"; return false; }

    FrameHandle fh{};
    YyCaptureMeta meta{};
    if (!dev->snapshot(channel, opt.captureWidth, opt.captureHeight, meta, fh)) {
        why = "snapshot failed";
        return false;
    }
    const bool ok = decodeFrameToBgr(fh, dev->pool(), bgr);
    dev->pool().release(fh);                  // 已解码成独立 cv::Mat，句柄可以立刻回池
    if (!ok) { why = "decode failed"; return false; }

    if (bgr.cols != opt.captureWidth || bgr.rows != opt.captureHeight) {
        cv::Mat resized;
        cv::resize(bgr, resized, cv::Size(opt.captureWidth, opt.captureHeight));
        bgr = resized;
    }
    return true;
}

// Python yongyao_silence.do_silence 的三条规则：全框 -> 闯入；head -> 未戴帽；fall -> 跌倒
std::vector<PersonAlarm> splitAlarms(const std::vector<PersonDetection>& dets,
                                     std::size_t& nHead, std::size_t& nFall) {
    std::vector<PersonAlarm> list;
    if (!dets.empty()) list.push_back({"人员闯入", dets});
    std::vector<PersonDetection> heads, falls;
    for (const PersonDetection& d : dets) {
        if (d.cls == "head") heads.push_back(d);
        else if (d.cls == "fall") falls.push_back(d);
    }
    nHead = heads.size();
    nFall = falls.size();
    if (!heads.empty()) list.push_back({"检测到未佩戴安全帽", heads});
    if (!falls.empty()) list.push_back({"检测到人员跌倒", falls});
    return list;
}

} // namespace

PersonOrchestrator::PersonOrchestrator() = default;
PersonOrchestrator::~PersonOrchestrator() = default;

bool PersonOrchestrator::open(const PersonOptions& o, std::string& err) {
    opt_ = o;
    if (o.channels.empty()) { err = "channels 为空"; return false; }
    if (!inspector_.load(o.inspector, err)) return false;

    nvrHttp_.reset(new CurlCliNvrHttpClient(o.nvrUser, o.nvrPass, 10));
    dev_.reset(new NvrDevice(4, o.framePoolBytes));
    dev_->setHttpClient(nvrHttp_.get());
    dev_->configureNvr(o.nvrIp, o.nvrUser, o.nvrPass, o.channels.front().channel,
                       o.captureWidth, o.captureHeight);

    DeviceConfig dc;
    dc.id   = 7001;
    dc.name = "person-nvr";
    dc.type = DeviceType::NVR;
    if (dev_->open(dc) != 0) {
        err = "nvr open failed: " + o.nvrIp;
        return false;
    }
    return true;
}

void PersonOrchestrator::handleNow(Task& t) {
    if (t.payload.topic != kRunTopic) return;
    // 一次任务 = 一次 run：边界清楚，跑完打一行收口（数量与耗时），
    // 内部不做 route/unit 分发——person 没有点位/预置位，抓图+推理就在这一拍里。
    const auto t0 = std::chrono::steady_clock::now();
    const unsigned long alarmsBefore = alarms_.load();
    cycle();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0).count();
    logx::info("person", "task done: cycles=%lu alarms=%lu (%lldms)",
               cycles_.load(), alarms_.load() - alarmsBefore, static_cast<long long>(ms));
}

void PersonOrchestrator::runOnce() {
    stopReq_.store(false);
    Task t;
    t.type = MsgType::COMMAND;
    t.payload.topic = kRunTopic;      // 和队列里那条完全同一条路径，单测/联调不会绕过收口
    handleNow(t);
}

void PersonOrchestrator::report(Json& req, const std::string& alarm, int channel) {
    if (opt_.reportUrl.empty()) {
        ++drop_;
        logx::warn("person", "report_url 为空，丢弃告警 '%s' (ch=%d)", alarm.c_str(), channel);
        return;
    }
    if (egress_) {
        // 交给 L1 egress 线程；这里只入队，不做网络 I/O
        Message m;
        m.type          = MsgType::EVENT;
        m.payload.json  = std::make_shared<Json>(req);
        m.egressUrl     = opt_.reportUrl;
        m.egressToken   = opt_.token;
        egress_->enqueueEgress(m);
        ++sent_;
        return;
    }
    if (http_) {
        const std::string body = req.dump();
        const int code = http_->post(opt_.reportUrl, opt_.token, body);
        if (code >= 200 && code < 300) {
            ++sent_;
            logx::info("person", "POST %s ch=%d ok (%d)", alarm.c_str(), channel, code);
        } else {
            ++drop_;
            logx::warn("person", "POST %s ch=%d failed (code=%d)", alarm.c_str(), channel, code);
        }
        return;
    }
    ++drop_;
    logx::warn("person", "no egress/http，丢弃告警 '%s' (ch=%d)", alarm.c_str(), channel);
}

void PersonOrchestrator::sendAlarms(const PersonChannelCfg& ch, const cv::Mat& bgr,
                                    const std::vector<PersonAlarm>& list) {
    for (const PersonAlarm& a : list) {
        const std::string imageB64 = encodeFrame(bgr, a.boxes);
        if (imageB64.empty()) {
            logx::warn("person", "ch=%d encode image failed, skip alarm '%s'",
                       ch.channel, a.msg);
            continue;
        }
        Json req = Json::object();
        req["alarmInfo"]      = Json(a.msg);
        req["channel_number"] = Json(ch.businessChannel);
        req["device_num"]     = Json(opt_.sip);
        req["image"]          = Json(imageB64);
        req["status"]         = Json(1);
        req["time"]           = Json(nowString());
        report(req, a.msg, ch.channel);
        ++alarms_;
    }
}

void PersonOrchestrator::cycle() {
    for (const PersonChannelCfg& ch : opt_.channels) {
        if (halted()) return;

        // 1) 取一帧 BGR（DEBUG_FRAME 短路 / NVR 抓图 / 池内解码 / 尺寸对齐）
        cv::Mat bgr;
        const char* why = "";
        if (!acquireBgr(dev_.get(), opt_, ch.channel, bgr, why)) {
            ++captureFail_;
            logx::warn("person", "ch=%d %s", ch.channel, why);
            continue;
        }
        ++captures_;

        // 2) 推理
        const auto t0 = std::chrono::steady_clock::now();
        std::vector<PersonDetection> dets;
        if (!inspector_.recognize(bgr, dets)) {
            logx::warn("person", "ch=%d inference failed", ch.channel);
            continue;
        }
        const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - t0).count();

        // 3) 三条规则 -> 逐条上报
        std::size_t nHead = 0, nFall = 0;
        const std::vector<PersonAlarm> list = splitAlarms(dets, nHead, nFall);
        sendAlarms(ch, bgr, list);

        // 4) 联调落图（生产 dumpDir_ 为空，整段跳过）
        if (!dumpDir_.empty()) {
            const unsigned long seq = cycles_.load();
            if (dumpFrame(dumpDir_, ch.channel, seq, bgr, dets))
                logx::info("person", "ch=%d dump person_ch%d_%03lu.jpg",
                           ch.channel, ch.channel, seq);
            else
                logx::warn("person", "ch=%d dump failed: %s", ch.channel, dumpDir_.c_str());
        }

        logx::info("person", "ch=%d dets=%zu head=%zu fall=%zu alarms=%zu (%lldms)",
                   ch.channel, dets.size(), nHead, nFall, list.size(), ms);
    }
    ++cycles_;
}

PersonOrchestrator::Stats PersonOrchestrator::stats() const {
    Stats s;
    s.cycles      = cycles_.load();
    s.captures    = captures_.load();
    s.captureFail = captureFail_.load();
    s.alarms      = alarms_.load();
    s.sent        = sent_.load();
    s.drop        = drop_.load();
    return s;
}

} // namespace iotbox
