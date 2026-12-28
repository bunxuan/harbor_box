// yongyao_chain_test.cpp — 永耀链独立测试（M1 协议 / M2 判定 / M3 采图 / 执行单元 / 全链路）
//
// 断言式测试, 与 demo(main.cpp 演示段) 解耦。运行: build/yongyao_test
// 返回码: 0=全部通过, 1=存在失败(失败项逐条打印)。
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "iotbox/core/json.h"
#include "iotbox/core/topics.h"
#include "iotbox/business/business.h"
#include "iotbox/core/hardware_metrics.h"
#include "iotbox/presentation/presentation.h"
#include "iotbox/vision/offset_estimator.h"
#include "iotbox/presentation/yongyao_codec.h"

using namespace iotbox;
using namespace std::chrono_literals;

static int gPass = 0, gFail = 0;
static void check(bool ok, const char* name) {
    std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", name);
    ok ? ++gPass : ++gFail;
}
static bool contains(const std::string& s, const std::string& sub) {
    return s.find(sub) != std::string::npos;
}
static const StageMetrics* findStage(const UnitMetrics& m, const std::string& name) {
    for (const auto& s : m.stages) if (s.name == name) return &s;
    return nullptr;
}
static ByteBuffer toBytes(const std::string& s) {
    ByteBuffer b;
    b.data.assign(s.begin(), s.end());
    return b;
}
static bool waitUntil(const std::function<bool()>& pred, int timeoutMs = 3000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}

// 假 NVR HTTP：只验证 NvrDevice 拼的 URL 和 JPEG 落槽，不碰真实网络。
class FakeNvrHttp final : public INvrHttpClient {
public:
    std::string lastGet, lastPut;
    bool get(const std::string& url, std::vector<std::uint8_t>& out) override {
        lastGet = url;
        out.assign({0xFF, 0xD8, 0xFF, 0xD9});   // 假 JPEG 头尾
        return true;
    }
    bool put(const std::string& url) override {
        lastPut = url;
        return true;
    }
};

// 记录所有上传请求的假上传器（不发网络），验证静默检测双阈值分流用。
class RecordingUploader final : public IImageUploader {
public:
    struct Rec {
        ImageUploadKind kind;
        std::string url, channel, resultText, captureTime;
        int presetSn;
        double confidence;
        std::size_t len;
    };
    std::vector<Rec> reqs;
    int upload(const ImageUploadRequest& req) override {
        reqs.push_back({req.kind, req.url, req.channel, req.resultText,
                        req.captureTime, req.presetSn, req.confidence, req.len});
        return 200;
    }
    int countKind(ImageUploadKind k) const {
        int n = 0;
        for (const auto& r : reqs) if (r.kind == k) ++n;
        return n;
    }
    const Rec* findKind(ImageUploadKind k, int presetSn) const {
        for (const auto& r : reqs) if (r.kind == k && r.presetSn == presetSn) return &r;
        return nullptr;
    }
};

// 阻塞式上传器：验证图片上传异步化——worker 卡在网络调用时编排线程仍能完成任务收口。
class BlockingUploader final : public IImageUploader {
public:
    int upload(const ImageUploadRequest& req) override {
        std::unique_lock<std::mutex> lk(m_);
        ++entered_;
        lastLen_ = req.len;
        cv_.notify_all();
        cv_.wait(lk, [this] { return release_; });
        ++completed_;
        return 200;
    }
    bool waitEntered(int timeoutMs) {
        std::unique_lock<std::mutex> lk(m_);
        return cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs), [this] { return entered_ > 0; });
    }
    void release() {
        {
            std::lock_guard<std::mutex> lk(m_);
            release_ = true;
        }
        cv_.notify_all();
    }
    int entered() const { std::lock_guard<std::mutex> lk(m_); return entered_; }
    int completed() const { std::lock_guard<std::mutex> lk(m_); return completed_; }
    std::size_t lastLen() const { std::lock_guard<std::mutex> lk(m_); return lastLen_; }
private:
    mutable std::mutex m_;
    std::condition_variable cv_;
    bool release_ = false;
    int entered_ = 0;
    int completed_ = 0;
    std::size_t lastLen_ = 0;
};

// 测试用 ReportUnit + UploadWorker 组合：按生产关闭顺序 ReportUnit 先于 UploadWorker。
struct ReportPipeline {
    UploadWorker uploadWorker;
    ReportUnit reportUnit;

    void init(RuntimeManager& rt, IMessageBus* bus, IImageUploader* uploader,
              IReportImageEncoder* encoder = nullptr) {
        uploadWorker.setUploader(uploader);
        reportUnit.configure(rt.profiles().orchestrator);
        reportUnit.init(rt);
        reportUnit.attachBus(bus);
        reportUnit.attachUploadWorker(&uploadWorker);
        reportUnit.setImageEncoder(encoder);
    }
    bool waitIdle(int timeoutMs = 3000) {
        return reportUnit.waitIdle(timeoutMs) && uploadWorker.waitIdle(timeoutMs);
    }
    void stop() {
        reportUnit.stop();
        uploadWorker.stop();
    }
};

// 批量配图替身：记录每帧 encodeBatch 调用次数/参数，并输出可区分的伪 base64。
class CountingBatchEncoder final : public IReportImageEncoder {
public:
    std::atomic<int> batchCalls{0};
    std::atomic<int> needPlainLast{-1};
    std::atomic<int> boxCountLast{-1};
    bool encodeBatch(const FrameHandle&, FrameBlockPool&, bool needPlain,
                     const std::vector<ReportImageBox>& boxes,
                     std::string& plainOut, std::vector<std::string>& boxedOut) override {
        batchCalls.fetch_add(1);
        needPlainLast.store(needPlain ? 1 : 0);
        boxCountLast.store(static_cast<int>(boxes.size()));
        plainOut = needPlain ? "PLAIN_IMG" : "";
        boxedOut.assign(boxes.size(), "");
        for (std::size_t i = 0; i < boxes.size(); ++i) boxedOut[i] = "BOX:" + boxes[i].text;
        return true;
    }
};

// 可控阻塞的配图替身：验证 ReportUnit 有界队列拒绝与帧释放。
class GatedBatchEncoder final : public IReportImageEncoder {
public:
    bool encodeBatch(const FrameHandle&, FrameBlockPool&, bool needPlain,
                     const std::vector<ReportImageBox>&,
                     std::string& plainOut, std::vector<std::string>& boxedOut) override {
        std::unique_lock<std::mutex> lk(m_);
        entered_ = true;
        cv_.notify_all();
        cv_.wait(lk, [this] { return release_; });
        plainOut = needPlain ? "GATED" : "";
        boxedOut.assign(0, std::string());
        return true;
    }
    bool waitEntered(int timeoutMs) {
        std::unique_lock<std::mutex> lk(m_);
        return cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs), [this] { return entered_; });
    }
    void release() {
        {
            std::lock_guard<std::mutex> lk(m_);
            release_ = true;
        }
        cv_.notify_all();
    }
private:
    std::mutex m_;
    std::condition_variable cv_;
    bool entered_ = false;
    bool release_ = false;
};

// 统一 Unit 指标测试替身：handleNow 睡眠几毫秒后正常返回。
class MetricsTypedUnit final : public TypedUnitBase<int> {
public:
    std::atomic<int> handled{0};
    int sleepMs = 2;
    explicit MetricsTypedUnit(int ms = 2) : sleepMs(ms) {}
private:
    void handleNow(int&) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
        handled.fetch_add(1);
    }
};

class MetricsWorkerUnit final : public WorkerUnitBase {
public:
    std::atomic<int> handled{0};
    int sleepMs = 2;
    explicit MetricsWorkerUnit(int ms = 2) : sleepMs(ms) {}
    UnitId id() const override { return 9001; }
private:
    void handleNow(Task&) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
        handled.fetch_add(1);
    }
};

// 第二步阶段观测测试替身：清晰度/ECC 各睡 2ms，保证对应阶段耗时 >0。
class SleepyClarity final : public IClarityEstimator {
public:
    bool estimate(const FrameHandle&, FrameBlockPool&, float& score) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        score = 200.f;
        return true;
    }
};

class SleepyOffset final : public IOffsetEstimator {
public:
    bool estimate(const FrameHandle&, FrameBlockPool&, const std::string&,
                  float& dx, float& dy) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        dx = 1.25f;
        dy = 0.5f;
        return true;
    }
};

// 模拟真机 RknnInspector 向 [infer] 单元上报内部阶段。
class StageReportingInspector final : public IInspector {
public:
    InferenceResult recognize(int, int, const FrameHandle&, FrameBlockPool&) override {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return InferenceResult{};
    }
    unsigned supportedTypeMask() const override { return 0x3FEu; }
    void fillStageMetrics(std::vector<StageMetrics>& out) const override {
        out.push_back(StageMetrics{"decode", 1, 100, 100});
        out.push_back(StageMetrics{"meter", 2, 500, 300});
    }
};

// 构造永耀下发命令 JSON（现行新协议形状：task 级 algo 逗号串 + preset_bus_id=null）。
//   chCount > 0: 复刻真实命令形状(通道数截断, 预置位数量取真实值 157/155/53)——协议测试用;
//   chCount == 0: 单通道任务, 预置位编号 from..to —— 执行单元测试用。
static std::string makeCommand(const char* msgId, int chCount, int from, int to) {
    Json cmd = Json::object();
    cmd["event"] = Json("/polling_task_config");
    cmd["message_id"] = Json(msgId);
    Json tasks = Json::array();
    const char* chans[3] = {"34020000001320000001", "34020000001320000002", "34020000001320000003"};
    const int counts[3] = {157, 155, 53};
    if (chCount > 0) {
        for (int i = 0; i < chCount && i < 3; ++i) {
            Json t = Json::object();
            t["task_name"] = Json(54);
            t["alarm_upload"] = Json("https://www.p-weishi.com:8403/bgd_interface/dataTrans/inspectionTour");
            t["camera_sip_id"] = Json("05741107011115434101");
            t["camera_channel"] = Json(chans[i]);
            t["algo"] = Json("MeterPointerValue,SwitchValue,DoorOpen,GlassBroken");
            Json pa = Json::array();
            for (int k = 0; k < counts[i]; ++k) {
                Json p = Json::object();
                p["preset_name"] = Json("预置位" + std::to_string(k + 2));
                p["preset_id"] = Json(k + 2);
                p["preset_bus_id"] = Json();          // 新协议恒为 null
                pa.push_back(p);
            }
            t["preset_algo"] = pa;
            tasks.push_back(t);
        }
    } else {
        Json t = Json::object();
        t["task_name"] = Json(54);
        t["alarm_upload"] = Json("https://www.p-weishi.com:8403/bgd_interface/dataTrans/inspectionTour");
        t["camera_sip_id"] = Json("05741107011115434101");
        t["camera_channel"] = Json(chans[0]);
        t["algo"] = Json("MeterPointerValue,SwitchValue,DoorOpen,GlassBroken");
        Json pa = Json::array();
        for (int sn = from; sn <= to; ++sn) {
            Json p = Json::object();
            p["preset_name"] = Json("预置位" + std::to_string(sn));
            p["preset_id"] = Json(sn);
            p["preset_bus_id"] = Json();
            pa.push_back(p);
        }
        t["preset_algo"] = pa;
        tasks.push_back(t);
    }
    cmd["task_config"] = tasks;
    return cmd.dump();
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);            // 无缓冲: 崩溃时也能看到崩溃点
    std::printf("======== YongYao chain test ========\n");

    // ============ T1. 协议下行: 命令归一(真实 3 通道命令, 粘包/半包) ============
    std::printf("-- T1 YongYaoCodec downlink normalization --\n");
    {
        YongYaoCodec codec;
        const std::string doc = makeCommand("t1-54", 3, 0, 0);
        const std::size_t half = doc.size() / 2;
        Message m;
        codec.feed(toBytes(doc.substr(0, half)));
        check(!codec.decode(m), "T1.1 half packet: first half does not frame");
        codec.feed(toBytes(doc.substr(half)));
        check(codec.decode(m), "T1.2 second half: decoded 1 command");
        check(m.type == MsgType::COMMAND && m.payload.topic == YongYaoCodec::TOPIC_CMD_INSPECTION,
              "T1.3 normalized to cmd/inspection COMMAND");
        Json& j = *m.payload.json;
        check(j.at("task_count").asInt() == 3, "T1.4 task_count=3");
        check(j["tasks"].size() == 3 &&
              j["tasks"][0].at("presetCount").asInt() == 157 &&
              j["tasks"][1].at("presetCount").asInt() == 155 &&
              j["tasks"][2].at("presetCount").asInt() == 53,
              "T1.5 3 channels preset counts 157/155/53");
        Json& t0 = j["tasks"][0];
        Json& ps = t0["presets"];
        check(ps[0].at("presetName").asString("") == "预置位2" &&
              ps[0].at("presetId").asInt() == 2,
              "T1.6 first preset fields correct");
        Json& algos = t0["algos"];
        check(algos.size() == 4 && algos[0].asString("") == "meterpointervalue" &&
              ps[0].at("presetBusId").asString("x") == "",
              "T1.8 algo string split+lowercased, preset_bus_id null -> empty");
        check(!codec.decode(m), "T1.7 buffer drained (no residual frame)");
    }

    // ============ T2. 协议下行: 未知事件透传 + 停止命令映射 ============
    std::printf("-- T2 unknown event / stop command --\n");
    {
        YongYaoCodec codec;
        Message m;
        codec.feed(toBytes("{\"event\":\"/some_new_event\",\"x\":1}"));
        check(codec.decode(m) && m.type == MsgType::EVENT &&
              m.payload.topic == YongYaoCodec::TOPIC_EVT_YONGYAO,
              "T2.1 unknown event -> evt/yongyao passthrough, not dropped");
        codec.feed(toBytes("{\"event\":\"/polling_task_stop\"}"));
        check(codec.decode(m) && m.type == MsgType::COMMAND &&
              m.payload.topic == YongYaoCodec::TOPIC_CMD_INSPECTION_STOP,
              "T2.2 /polling_task_stop -> cmd/inspection-stop");
    }

    // ============ T3. 协议上行: 归一报告 -> 永耀上报报文(以现役 inspection 为准, snake_case) ============
    std::printf("-- T3 YongYaoCodec uplink encoding --\n");
    {
        InspectionJudge judge;
        YyCalibration cal; cal.type = 2; cal.x1 = 500; cal.y1 = 400; cal.x2 = 560; cal.y2 = 460;
        const YyJudgeResult r = judge.judge(
            { {"KaiGuanOFF", 0.92f, 515, 415, 555, 455} }, cal, 10, 5);
        JsonPtr rep = assembleYyReport("54", "05741107011115434101", "34020000001320000001",
                                       "预置位2", 2, 2, 2, 1, 157, r, 1764490980000LL);
        YongYaoCodec codec;
        Message m;
        m.type = MsgType::EVENT;
        m.payload.topic = YongYaoCodec::TOPIC_EVT_REPORT;
        m.payload.json = rep;
        ByteBuffer out;
        check(codec.encode(m, out), "T3.1 encode ok");
        const std::string wire(reinterpret_cast<const char*>(out.data.data()), out.data.size());
        // 上行格式以现役生产版 inspection assemble_report 为准: snake_case 原样透传
        check(contains(wire, "\"task_name\":\"54\"") &&
              contains(wire, "\"camera_sip_id\":\"05741107011115434101\"") &&
              contains(wire, "\"camera_channel\":\"34020000001320000001\""),
              "T3.2 task/device/channel fields (snake_case)");
        check(contains(wire, "\"preset_total\":157") &&
              contains(wire, "\"preset_task_success\":1") &&
              contains(wire, "\"current_preset\":{\"preset_bus_id\":2,\"preset_id\":2,\"preset_name\":\"预置位2\"}"),
              "T3.3 counter/preset fields");
        check(contains(wire, "\"alarm_type\":\"SwitchValue\"") &&
              contains(wire, "\"alarm_value\":\"开关关\"") &&
              contains(wire, "\"alarm_time_stamp\":1764490980000"),
              "T3.4 alarm item fields");
        check(!contains(wire, "cameraSipId") && !contains(wire, "alarmItems"),
              "T3.5 no camelCase leakage (matches production format)");

        // 报告配图: 传了 base64 就原样透传, 没传(无出图能力)回落占位串
        JsonPtr withImg = assembleYyReport("54", "sip", "ch", "预置位2", 2, 2, 2, 1, 1, r,
                                           1764490980000LL, "/9j/AAAA");
        check((*withImg)["result"][0].at("image").asString("") == "/9j/AAAA",
              "T3.6 image base64 passthrough");
        JsonPtr noImg = assembleYyReport("54", "sip", "ch", "预置位2", 2, 2, 2, 1, 1, r,
                                          1764490980000LL);
        check((*noImg)["result"][0].at("image").asString("") == "PHOTO_BASE64_SLICE",
              "T3.7 no encoder -> placeholder kept");
    }

    // ============ T4. 判定器: 匹配/换算/直判/替换表/死区/失败 ============
    std::printf("-- T4 InspectionJudge --\n");
    {
        InspectionJudge judge;
        YyCalibration cal; cal.type = 2; cal.x1 = 500; cal.y1 = 400; cal.x2 = 560; cal.y2 = 460;
        YyJudgeResult r = judge.judge({ {"KaiGuanOFF", 0.9f, 515, 415, 555, 455} }, cal, 10, 5);
        check(r.matched && r.alarmValue == "开关关", "T4.1 offset align + nearest match -> switch value");

        cal.type = 1; cal.x1 = 200; cal.y1 = 300; cal.x2 = 320; cal.y2 = 420; cal.range = 300;
        r = judge.judge({ {"YiBiao", 0.9f, 210, 310, 310, 410, 45.f} }, cal, 0, 0);
        check(r.matched && r.alarmValue == "指针值: 150.00" &&
              r.alarmType == std::string("MeterPointerValue"),
              "T4.2 meter angle45/range300 -> 150.00");
        r = judge.judge({ {"YiBiao", 0.9f, 210, 310, 310, 410, 12.f} }, cal, 0, 0);
        check(r.matched && r.alarmValue == "指针值: 0.00", "T4.3 deadzone angle<15 -> 0.00");

        cal.type = 2; cal.x1 = 500; cal.y1 = 400; cal.x2 = 560; cal.y2 = 460;
        cal.range = 0; cal.replaceText = "KaiGuanOFF:开关处于分闸位置";
        r = judge.judge({ {"KaiGuanOFF", 0.9f, 515, 415, 555, 455} }, cal, 0, 0);
        check(r.matched && r.alarmValue == "开关关" &&
              r.alarmDesc == "开关处于分闸位置",
              "T4.4 replaceText overrides desc (value unchanged)");

        YyCalibration door; door.type = 4;
        r = judge.judge({ {"box_open", 0.9f, 1, 1, 2, 2} }, door, 0, 0);
        check(r.matched && r.alarmValue == "检测到箱门打开" &&
              r.alarmType == std::string("DoorOpen"), "T4.5 door open direct judge");
        YyCalibration glass; glass.type = 5;
        r = judge.judge({ {"broken", 0.9f, 1, 1, 2, 2} }, glass, 0, 0);
        check(r.matched && r.alarmValue == "检测到门窗破碎" &&
              r.alarmType == std::string("GlassBroken"),
              "T4.6 glass broken direct judge (Python bug fixed)");
        r = judge.judge({}, glass, 0, 0);
        check(r.matched && r.alarmValue == "未检测到门窗破碎", "T4.7 no target -> not broken");

        r = judge.judge({ {"KaiGuanOFF", 0.9f, 515, 415, 555, 455} }, cal, 0, 0);
        check(r.matched && r.hasBox && r.bx1 == 515 && r.by2 == 455,
              "T4.9 matched box kept for report image (current-frame coords)");
        r = judge.judge({ {"KaiGuanOFF", 0.9f, 610, 510, 650, 550} }, cal, 0, 0);
        check(!r.matched && r.alarmValue.empty(), "T4.8 distance >60px -> fail");
    }

    // ============ T5. 采图时序: 直接成功/失焦重试/持续模糊照用/帧池纪律 ============
    std::printf("-- T5 PresetCapturer over NvrDevice --\n");
    {
        DeviceManager reg;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7001; dc.type = DeviceType::NVR; dc.name = "nvr-test";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        reg.registerDevice(std::move(dev));
        const DeviceId id = dc.id;
        DeviceControlService ctl; ctl.attach(&reg);

        HikConfig cfg; cfg.dwellMs = 10;
        PresetCapturer cap;
        cap.attach(raw, &ctl, id, &raw->pool(), cfg);
        raw->injectBlurryOnce(1, 3, 90.f);
        for (int i = 0; i < 3; ++i) raw->injectBlurryOnce(1, 4, 60.f);

        auto o1 = cap.capturePreset(1, 2);
        check(o1.ok && o1.meta.attempts == 1 && o1.meta.clarity == 200.f,
              "T5.1 normal preset passed in 1 attempt");
        const FrameHandle h1 = o1.frame.handle();
        check(raw->pool().refsOf(h1) == 1, "T5.2 frame handle refs=1");
        o1.frame.reset();
        check(raw->pool().refsOf(h1) == 0, "T5.3 FrameLease reset releases, refcount zero, back to pool");
        {
            FrameMeta staleMeta;
            raw->pool().retain(h1);
            check(raw->pool().refsOf(h1) == 0 &&
                  raw->pool().map(h1) == nullptr &&
                  !raw->pool().getMeta(h1, staleMeta) &&
                  !raw->pool().setMeta(h1, staleMeta),
                  "T5.3b zero-ref stale handle cannot retain/map/getMeta/setMeta");
        }
        auto o2 = cap.capturePreset(1, 3);
        check(o2.ok && o2.meta.attempts == 2 && o2.meta.clarity == 200.f,
              "T5.4 blurry retry: 2nd attempt ok");
        const FrameHandle h2 = o2.frame.handle();
        o2.frame.reset();
        // Python 口径: 第 3 次仍糊也照用(不丢点), 只在中间轮次重拍
        auto o3 = cap.capturePreset(1, 4);
        check(o3.ok && o3.meta.attempts == 3 && o3.meta.clarity < 120.f,
              "T5.5 persistently blurry: 3rd attempt used anyway (python parity)");
        o3.frame.reset();
        auto o4 = cap.capturePreset(1, 5);
        check(o4.ok && o4.frame.handle().epoch > h2.epoch,
              "T5.6 slot reuse epoch increments (anti-ABA)");
        o4.frame.reset();
        check(cap.goHome(1), "T5.7 go home preset 1");

        // —— T5.8 真机 ISAPI 拼 URL / JPEG 落槽（假 HTTP，不碰真实 NVR） ——
        FakeNvrHttp fake;
        raw->setHttpClient(&fake);
        raw->configureNvr("192.168.31.99", "admin", "pw", 1, 960, 540);
        Json a = Json::object();
        a["action"] = Json("gotoPreset");
        a["channel"] = Json(static_cast<std::int64_t>(1));
        a["presetSn"] = Json(static_cast<std::int64_t>(2));
        check(raw->control(Command{}, makeJson(std::move(a))) == 0,
              "T5.8 real control goto returns ok");
        check(contains(fake.lastPut, "/ISAPI/ContentMgmt/PTZCtrlProxy/channels/1/presets/2/goto"),
              "T5.9 goto URL uses local channel + preset");
        FrameHandle jh; YyCaptureMeta jm;
        check(raw->snapshot(1, 960, 540, jm, jh), "T5.10 real snapshot returns a frame");
        check(contains(fake.lastGet, "/ISAPI/Streaming/channels/101/picture?videoResolutionWidth=960"),
              "T5.11 picture URL uses channel*100+1 + resolution");
        void* jp = raw->pool().map(jh);
        const std::uint8_t* jb = static_cast<std::uint8_t*>(jp);
        check(jb && jb[0] == 0xFF && jb[1] == 0xD8, "T5.12 JPEG bytes landed in frame slot");
        {
            FrameLease lease(&raw->pool(), jh);
            check(raw->pool().refsOf(jh) == 1 && static_cast<bool>(lease),
                  "T5.13 FrameLease owns acquired frame");
            {
                FrameLease moved = std::move(lease);
                check(!static_cast<bool>(lease) && static_cast<bool>(moved) &&
                      raw->pool().refsOf(jh) == 1,
                      "T5.14 FrameLease move transfers single ownership");
            }
            check(raw->pool().refsOf(jh) == 0 && raw->pool().inUse() == 0,
                  "T5.15 FrameLease destructor returns frame to pool");
        }
        raw->setHttpClient(nullptr);
    }

    // ============ T6. 执行单元(正式接线): 完整巡检 + 停止中止 + 总线/egress ============
    std::printf("-- T6 Orchestrator yongyao full chain --\n");
    {
        MessageBus bus;
        AuthService auth;
        PresentationLayer layer;
        JsonPtr cfgNoop;
        layer.init(cfgNoop, &bus, &auth);
        auth.allowConnection(1);                 // 平台链路连接级信任(永耀下发不带 token)
        RecordingHttpClient http;
        layer.setHttpClient(&http);

        DeviceManager devices;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7002; dc.type = DeviceType::NVR; dc.name = "nvr-run";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        const DeviceId camId = dc.id;
        devices.registerDevice(std::move(dev));
        DeviceControlService control; control.attach(&devices);

        HikConfig cfg; cfg.dwellMs = 25;          // 放慢时序, 保证停止注入时任务仍在跑
        MockInspector ins;
        raw->injectBlurryOnce(1, 3, 90.f);
        for (int i = 0; i < 3; ++i) raw->injectBlurryOnce(1, 4, 60.f);

        RuntimeManager rt;
        DefaultProfileProvider prof;
        rt.init(prof.forPlatform(PlatformId::RK3588));
        ReportPipeline rp;
        rp.init(rt, &bus, nullptr, nullptr);
        InspectionOrchestrator orch;
        orch.configure(rt.profiles().orchestrator);
        orch.init(rt);
        orch.setReportUnit(&rp.reportUnit);
        // 永耀两单元: 采图(阻塞时序在自己的线程) + 推理(真机换 RKNN 实现)
        YyCaptureUnit capUnit;
        capUnit.configure(rt.profiles().stream);   // 单线程采图单元
        capUnit.init(rt);
        YyInferUnit infUnit;
        infUnit.configure(rt.profiles().detect);    // 真机按 NPU 核数扩线程
        infUnit.init(rt);
        capUnit.attach(&devices, &control, camId, &raw->pool(), cfg, &orch);
        infUnit.attach(&raw->pool(), &ins, &orch);
        orch.attach(rt, nullptr, &bus, nullptr);  // 永耀路径不用设备/控制
        orch.attachInspectionUnits(&capUnit, &infUnit);
        orch.setReportToken("test-token");

        YyCalibration c2; c2.type = 2; c2.x1 = 500; c2.y1 = 400; c2.x2 = 560; c2.y2 = 460;
        orch.setCalibration(1, 2, c2);
        YyCalibration c1; c1.type = 1; c1.x1 = 200; c1.y1 = 300; c1.x2 = 320; c1.y2 = 420; c1.range = 300;
        orch.setCalibration(1, 3, c1);
        YyCalibration c4; c4.type = 4;
        orch.setCalibration(1, 5, c4);
        YyCalibration c5; c5.type = 5;
        orch.setCalibration(1, 6, c5);
        orch.setChannelMap("34020000001320000001", 1);   // camera.json 映射: 业务通道 -> 本地通道
        ins.setScene(2, { {"KaiGuanOFF", 0.92f, 515, 415, 555, 455} });
        ins.setScene(3, { {"YiBiao", 0.95f, 210, 310, 310, 410, 45.f} });
        ins.setScene(5, { {"box_open", 0.90f, 100, 100, 200, 200} });

        bus.subscribe(topics::kCmdInspection, [&orch](const Message& m) { orch.submit(m); });
        bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) { layer.enqueueEgress(m); });
        bus.subscribe(topics::kCmdInspectionStop, [&](const Message&) { orch.requestStop(); });
        capUnit.start();
        infUnit.start();
        rp.uploadWorker.start();
        rp.reportUnit.start();
        orch.start();
        layer.start();

        // 第一轮: 完整巡检 5 预置位
        ByteBuffer cmdRaw = toBytes(makeCommand("t6-run", 0, 2, 6));
        layer.injectInbound(1, cmdRaw);
        waitUntil([&] { return orch.processedCount() == 4 && orch.reportCount() == 4; }, 3000);
        const std::size_t round1 = orch.reportCount();
        check(orch.processedCount() == 4 && round1 == 4,
              "T6.1 full run: 4/4 calibrated presets judged and reported (p4 has no calibration -> not routed)");

        // 第二轮: 中途停止
        cmdRaw = toBytes(makeCommand("t6-stop", 0, 2, 6));
        layer.injectInbound(1, cmdRaw);
        std::this_thread::sleep_for(60ms);
        {
            Json stop = Json::object();
            stop["event"] = Json("/polling_task_stop");
            stop["message_id"] = Json("stop");
            layer.injectInbound(1, toBytes(stop.dump()));
        }
        waitUntil([&] { return orch.phase() == InspPhase::DONE && orch.abortedCount() >= 1; }, 2000);
        check(orch.abortedCount() >= 1, "T6.2 stop command aborted remaining presets");
        waitUntil([&] { return orch.reportCount() > round1; }, 2000);
        check(orch.reportCount() > round1, "T6.3 presets done before stop still reported");

        // egress 全部发出: 永耀报告走 HTTP POST(alarm_upload), 不再占 MQTT 发送口
        rp.reportUnit.waitIdle(3000);
        waitUntil([&] { return http.postCount() == orch.reportCount(); }, 2000);
        check(http.postCount() == orch.reportCount(), "T6.4 egress HTTP posts == reports (no loss)");
        check(http.lastUrl == "https://www.p-weishi.com:8403/bgd_interface/dataTrans/inspectionTour" &&
              http.lastToken == "test-token",
              "T6.5 egress target/token from command, not config default");
        orch.requestStop();
        capUnit.stop();
        infUnit.stop();
        orch.stop();
        rp.stop();
        layer.stop();
    }

    // ============ T7. L1 前置过滤/鉴权/字段归一 ============
    std::printf("-- T7 L1 retain / topic / auth / normalization --\n");
    {
        // 7.1 数字 message_id -> 字符串; 数字 preset_bus_id -> 字符串
        YongYaoCodec codec;
        Message m;
        codec.feed(toBytes(makeCommand("54", 0, 2, 2)));
        check(codec.decode(m) && (*m.payload.json)["message_id"].asString("") == "54",
              "T7.1 numeric message_id normalized to string");
        check((*m.payload.json)["tasks"][0]["presets"][0]["presetBusId"].asString("x") == "",
              "T7.2 preset_bus_id null -> empty string (new protocol always null)");

        // 7.3 坏帧不递归: 一个坏对象 + 一条合法命令, 一次 decode 应跳过坏帧拿到命令
        codec.feed(toBytes("{bad}"));
        codec.feed(toBytes(makeCommand("t7", 0, 2, 2)));
        check(codec.decode(m) && m.payload.topic == YongYaoCodec::TOPIC_CMD_INSPECTION,
              "T7.3 bad frame skipped, next valid command decoded (no recursion)");

        // 7.4 retain / 非订阅主题: 端点层直接丢弃
        MqttEndpoint ep;
        int got = 0;
        ep.subscribeTopic("/mengbian/intelligent/");
        ep.onReceive([&](ConnId, const std::string& t, const ByteBuffer&, bool) {
            if (t.rfind("/mengbian/intelligent/", 0) == 0) ++got;
        });
        const ByteBuffer body = toBytes("{}");
        check(!ep.deliver(1, "/mengbian/intelligent/0574", body, true) &&
              ep.retainedDropped() == 1, "T7.4 retained message dropped");
        check(!ep.deliver(1, "/other/topic", body, false) &&
              ep.topicDropped() == 1, "T7.5 non-subscribed topic dropped");
        check(ep.deliver(1, "/mengbian/intelligent/0574", body, false) && got == 1,
              "T7.6 subscribed topic passes to L1");

        // 7.7 鉴权: 未授权连接不进总线; 授权连接才进
        MessageBus bus;
        AuthService auth;
        PresentationLayer layer;
        JsonPtr cfgNoop;
        layer.init(cfgNoop, &bus, &auth);
        auth.allowConnection(7);
        std::size_t inbound = 0;
        bus.subscribe(topics::kCmdInspectionStop, [&](const Message&) { ++inbound; });
        const ByteBuffer stop = toBytes("{\"event\":\"/polling_task_stop\"}");
        layer.injectInbound(8, stop);
        check(inbound == 0, "T7.7 unauthorized connection dropped before bus");
        layer.injectInbound(7, stop);
        check(inbound == 1, "T7.8 trusted connection published to bus");

        // 7.9 主题前缀信任: 独立于连接白名单放行平台消息
        layer.trustInbound("/mengbian/intelligent/");
        layer.injectInbound(99, "/mengbian/intelligent/0574", stop, false);
        check(inbound == 2, "T7.9 trusted topic prefix bypasses connection whitelist");

        // 7.10 无 egressUrl 不再回落到空 MQTT send, 明确返回失败
        RecordingHttpClient http;
        layer.setHttpClient(&http);
        Message noUrl;
        noUrl.payload.topic = topics::kEvtInspectionReport;
        noUrl.payload.json = Json::parse("{}");
        check(layer.report(noUrl) < 0 && http.postCount() == 0,
              "T7.10 report without egressUrl returns explicit failure (no silent MQTT fallback)");
    }

    // ============ T8. 静默检测双阈值分流 ============
    std::printf("-- T8 confidence dual-threshold routing --\n");
    {
        MessageBus bus;
        AuthService auth;
        PresentationLayer layer;
        JsonPtr cfgNoop;
        layer.init(cfgNoop, &bus, &auth);
        auth.allowConnection(1);
        RecordingHttpClient http;
        layer.setHttpClient(&http);

        DeviceManager devices;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7102; dc.type = DeviceType::NVR; dc.name = "nvr-thr";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        const DeviceId camId = dc.id;
        devices.registerDevice(std::move(dev));
        DeviceControlService control; control.attach(&devices);

        HikConfig cfg; cfg.dwellMs = 25;
        MockInspector ins;

        RuntimeManager rt;
        DefaultProfileProvider prof;
        rt.init(prof.forPlatform(PlatformId::RK3588));
        InspectionOrchestrator orch;
        orch.configure(rt.profiles().orchestrator);
        orch.init(rt);
        YyCaptureUnit capUnit;
        capUnit.configure(rt.profiles().stream);
        capUnit.init(rt);
        YyInferUnit infUnit;
        infUnit.configure(rt.profiles().detect);
        infUnit.init(rt);
        capUnit.attach(&devices, &control, camId, &raw->pool(), cfg, &orch);
        infUnit.attach(&raw->pool(), &ins, &orch);
        orch.attach(rt, nullptr, &bus, nullptr);
        orch.attachInspectionUnits(&capUnit, &infUnit);
        orch.setReportToken("t8-token");

        RecordingUploader up;
        orch.setUploadDefaults("http://inspection.test/upload", "http://silent.test/upload");
        orch.setConfidenceThresholds(0.1f, 0.6f);
        ReportPipeline rp;
        rp.init(rt, &bus, &up, nullptr);
        orch.setReportUnit(&rp.reportUnit);

        YyCalibration c2; c2.type = 2; c2.x1 = 500; c2.y1 = 400; c2.x2 = 560; c2.y2 = 460;
        orch.setCalibration(1, 2, c2);
        YyCalibration c1; c1.type = 1; c1.x1 = 200; c1.y1 = 300; c1.x2 = 320; c1.y2 = 420; c1.range = 300;
        orch.setCalibration(1, 3, c1);
        YyCalibration c4; c4.type = 4;
        orch.setCalibration(1, 5, c4);
        YyCalibration c5; c5.type = 5;
        orch.setCalibration(1, 6, c5);
        orch.setChannelMap("34020000001320000001", 1);   // camera.json 映射: 业务通道 -> 本地通道
        ins.setScene(2, { {"KaiGuanOFF", 0.92f, 515, 415, 555, 455} });   // 高置信: 永耀 + silent
        ins.setScene(3, { {"YiBiao", 0.45f, 210, 310, 310, 410, 45.f} }); // 中置信: 仅 silent
        ins.setScene(5, { {"box_open", 0.05f, 100, 100, 200, 200} });     // 低置信: 丢弃
        // preset 6 不设 scene -> type5 未检出 -> 照旧上报永耀

        bus.subscribe(topics::kCmdInspection, [&orch](const Message& m) { orch.submit(m); });
        bus.subscribe(topics::kCmdSnapshot,   [&orch](const Message& m) { orch.submit(m); });
        bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) { layer.enqueueEgress(m); });
        capUnit.start();
        infUnit.start();
        rp.uploadWorker.start();
        rp.reportUnit.start();
        orch.start();
        layer.start();

        ByteBuffer cmdRaw = toBytes(makeCommand("t8-run", 0, 2, 6));
        layer.injectInbound(1, cmdRaw);
        waitUntil([&] { return orch.phase() == InspPhase::DONE; }, 3000);
        rp.waitIdle(3000);            // 等 ReportUnit 编完/发完报告，UploadWorker 上传完
        waitUntil([&] { return http.postCount() == 2; }, 2000);

        check(orch.processedCount() == 4, "T8.1 all 4 business points judged");
        check(orch.reportCount() == 2 && http.postCount() == 2,
              "T8.2 only high-confidence hit + no-detection reported to platform (2)");
        check(up.countKind(ImageUploadKind::SILENT) == 2,
              "T8.3 silent uploads: high-confidence + mid-confidence = 2 (low dropped, no-detection skipped)");
        const auto* hi = up.findKind(ImageUploadKind::SILENT, 2);
        check(hi && hi->url == "http://silent.test/upload" && !hi->resultText.empty() &&
              hi->confidence > 0.9 && hi->len > 0 && !hi->captureTime.empty(),
              "T8.4 high-confidence hit also uploaded to silent with image/result_text/confidence");
        const auto* mid = up.findKind(ImageUploadKind::SILENT, 3);
        check(mid && mid->confidence > 0.4 && mid->confidence < 0.5 && !mid->resultText.empty(),
              "T8.5 mid-confidence hit only uploaded to silent (not reported to platform)");
        check(up.findKind(ImageUploadKind::SILENT, 5) == nullptr &&
              up.findKind(ImageUploadKind::SILENT, 6) == nullptr,
              "T8.6 below-low hit dropped; no-detection not sent to silent");

        // —— kCmdSnapshot: 不看报文的 channel/preset 表, 固定拍全部已映射摄像头 × 各自全部标定预置位 ——
        const std::string snapCmd =
            "{\"event\":\"/snapshot_task_config\",\"message_id\":\"t8-snap\","
            "\"task_config\":[{\"task_name\":77,\"upload_url\":\"http://snap.test/upload\"}]}";
        layer.injectInbound(1, toBytes(snapCmd));
        waitUntil([&] { return orch.phase() == InspPhase::DONE && orch.processedCount() == 8; }, 4000);
        rp.waitIdle(3000);            // ReportUnit 拷贝/交上传 + UploadWorker 完成
        int insUp = 0;
        bool got2 = false, got3 = false, got5 = false, got6 = false, urlOk = true, bytesOk = true;
        for (const auto& u : up.reqs) {
            if (u.kind != ImageUploadKind::INSPECTION) continue;
            ++insUp;
            if (u.url != "http://snap.test/upload") urlOk = false;
            if (u.len == 0 || u.captureTime.empty()) bytesOk = false;
            if (u.presetSn == 2) got2 = true;
            if (u.presetSn == 3) got3 = true;
            if (u.presetSn == 5) got5 = true;
            if (u.presetSn == 6) got6 = true;
        }
        check(insUp == 4 && got2 && got3 && got5 && got6 && urlOk && bytesOk,
              "T8.7 kCmdSnapshot captures all calibrated presets of mapped camera and uploads image");
        check(orch.reportCount() == 2,
              "T8.8 snapshot capture line uploads only (no report to platform)");

        orch.requestStop();
        capUnit.stop();
        infUnit.stop();
        orch.stop();
        rp.stop();
        layer.stop();
    }

    // ============ T9. 归一 JSON -> 强类型批次（解析/校验） ============
    std::printf("-- T9 batch parsing / validation --\n");
    {
        YongYaoCodec codec;
        Message m;
        codec.feed(toBytes(makeCommand("t9-1", 0, 2, 4)));
        check(codec.decode(m), "T9.0 normalized inspection command decoded");
        InspectionBatch b;
        const bool ok = InspectionOrchestrator::parseInspectionBatch(*m.payload.json, b);
        check(ok && b.batchId == "t9-1" && b.tasks.size() == 1 &&
              b.tasks[0].cameraChannel == "34020000001320000001" &&
              b.tasks[0].algoMask != 0 && b.tasks[0].presets.size() == 3 &&
              b.tasks[0].presets[0].presetSn == 2 && b.tasks[0].presets[2].presetSn == 4,
              "T9.1 parseInspectionBatch -> typed batch (mask + preset refs)");
        check(b.tasks[0].presets[1].presetName == "预置位3",
              "T9.2 presetName carried into PresetRef");

        Json bad = Json::object();
        bad["message_id"] = Json("x");
        InspectionBatch b2;
        check(!InspectionOrchestrator::parseInspectionBatch(bad, b2),
              "T9.3 missing tasks[] -> parse false");

        // 逐项容错: 认不出 algo 的 task 跳过、presetId 无效的预置位跳过, 不丢整批
        Json cmd = Json::object();
        cmd["message_id"] = Json("t9-2");
        Json tasks = Json::array();
        Json t1 = Json::object();
        t1["taskName"] = Json("bad-algo");
        t1["cameraSipId"] = Json("s");
        t1["cameraChannel"] = Json("ch1");
        t1["alarmUpload"] = Json("u");
        Json a1 = Json::array(); a1.push_back(Json("nope")); t1["algos"] = a1;
        Json p1 = Json::array();
        Json pp = Json::object(); pp["presetId"] = Json(2); p1.push_back(pp);
        t1["presets"] = p1;
        tasks.push_back(t1);
        Json t2 = Json::object();
        t2["taskName"] = Json("ok");
        t2["cameraSipId"] = Json("s");
        t2["cameraChannel"] = Json("ch1");
        t2["alarmUpload"] = Json("u");
        Json a2 = Json::array(); a2.push_back(Json("switchvalue")); t2["algos"] = a2;  // codec 已归一为小写
        Json p2 = Json::array();
        Json pGood = Json::object(); pGood["presetId"] = Json(3); p2.push_back(pGood);
        Json pBad  = Json::object(); pBad["presetId"]  = Json(0); p2.push_back(pBad);
        t2["presets"] = p2;
        tasks.push_back(t2);
        cmd["tasks"] = tasks;
        InspectionBatch b3;
        const bool ok3 = InspectionOrchestrator::parseInspectionBatch(cmd, b3);
        check(ok3 && b3.tasks.size() == 1 && b3.tasks[0].taskName == "ok" &&
              b3.tasks[0].presets.size() == 1 && b3.tasks[0].presets[0].presetSn == 3 &&
              b3.tasks[0].presets[0].presetName == "预置位3",
              "T9.4 invalid task/preset skipped individually (no whole-batch drop)");

        Json sc = Json::object();
        sc["message_id"] = Json("s-1");
        Json st = Json::object();
        st["taskName"] = Json("snap");
        st["cameraSipId"] = Json("sip");
        st["cameraChannel"] = Json("ch1");
        st["uploadUrl"] = Json("http://u/upload");
        Json sts = Json::array(); sts.push_back(st);
        sc["tasks"] = sts;
        SnapshotBatch sb;
        check(InspectionOrchestrator::parseSnapshotBatch(sc, sb) && sb.batchId == "s-1" &&
              sb.taskName == "snap" && sb.uploadUrl == "http://u/upload",
              "T9.5 parseSnapshotBatch -> batchId + uploadUrl (no preset list used)");

        // 真实 /snapshot_task_config 可以没有 camera_channel / preset_list，照样能归一+解析
        YongYaoCodec snapCodec;
        Message sm;
        snapCodec.feed(toBytes(
            "{\"event\":\"/snapshot_task_config\",\"message_id\":4302,"
            "\"task_config\":[{\"task_name\":1,\"upload_url\":\"http://u2/upload\"}]}"));
        SnapshotBatch sb2;
        check(snapCodec.decode(sm) &&
              InspectionOrchestrator::parseSnapshotBatch(*sm.payload.json, sb2) &&
              sb2.batchId == "4302" && sb2.uploadUrl == "http://u2/upload",
              "T9.6 snapshot command without camera_channel/preset_list still decodes");
    }

    // ============ T10. BoundedQueue：容量/背压/丢弃钩子/MPMC ============
    std::printf("-- T10 BoundedQueue capacity / drop policies / MPMC --\n");
    {
        BoundedQueue<int> q(3, DropPolicy::REJECT);
        check(q.watermark() == 0 && q.tryPush(1) && q.tryPush(2) && q.tryPush(3),
              "T10.1 REJECT accepts up to element capacity");
        check(!q.tryPush(4) && q.watermark() == 3,
              "T10.2 REJECT rejects overflow with exact element-count bound");
        int v = 0;
        const bool p1 = q.waitPop(v, 10) && v == 1;
        const bool p2 = q.waitPop(v, 10) && v == 2;
        const bool p3 = q.waitPop(v, 10) && v == 3;
        check(p1 && p2 && p3 && q.watermark() == 0,
              "T10.3 FIFO order preserved");
        check(!q.waitPop(v, 5), "T10.4 waitPop times out on empty queue");
    }
    {
        BoundedQueue<int> q(3, DropPolicy::DISCARD_OLDEST);
        std::vector<int> discarded;
        BoundedQueue<int>* qp = &q;
        q.setDiscardHook([&, qp](int& v) {
            // 回调应已脱离队列锁：watermark() 能正常加锁返回（若锁内调用这里会死锁）
            discarded.push_back(v);
            (void)qp->watermark();
        });
        q.tryPush(1); q.tryPush(2); q.tryPush(3);
        const bool ok4 = q.tryPush(4);
        check(ok4 && q.watermark() == 3 && discarded.size() == 1 && discarded[0] == 1,
              "T10.5 DISCARD_OLDEST evicts exactly oldest element and calls hook once");
        int v = 0;
        const bool fifo = q.waitPop(v, 10) && v == 2 &&
                          q.waitPop(v, 10) && v == 3 &&
                          q.waitPop(v, 10) && v == 4;
        check(fifo, "T10.6 DISCARD_OLDEST keeps remaining elements in FIFO order");
    }
    {
        BoundedQueue<int> q(2, DropPolicy::DISCARD_NEWEST);
        int hookCalls = 0;
        q.setDiscardHook([&](int&) { ++hookCalls; });
        const bool a = q.tryPush(1) && q.tryPush(2);
        const bool b = q.tryPush(3);
        int v = 0;
        check(a && !b && hookCalls == 0 && q.watermark() == 2 &&
              q.waitPop(v, 10) && v == 1 && q.waitPop(v, 10) && v == 2,
              "T10.7 DISCARD_NEWEST rejects incoming without hook or enqueue");
    }
    {
        // 多生产者/多消费者：容量 64 下 2P 各 500 条、2C 全部收齐，不丢不重。
        BoundedQueue<int> q(64, DropPolicy::REJECT);
        constexpr int kPerProducer = 500;
        constexpr int kTotal = 2 * kPerProducer;
        std::atomic<int> consumed{0};
        std::atomic<long long> sum{0};
        auto producer = [&](int base) {
            for (int i = 0; i < kPerProducer; ++i) {
                while (!q.tryPush(base + i)) std::this_thread::yield();
            }
        };
        auto consumer = [&]() {
            int v = 0;
            const auto deadline = std::chrono::steady_clock::now() + 5s;
            while (consumed.load() < kTotal && std::chrono::steady_clock::now() < deadline) {
                if (q.waitPop(v, 20)) {
                    sum.fetch_add(v);
                    consumed.fetch_add(1);
                }
            }
        };
        std::thread p1(producer, 0), p2(producer, 1000);
        std::thread c1(consumer), c2(consumer);
        p1.join(); p2.join(); c1.join(); c2.join();
        long long expect = 0;
        for (int i = 0; i < kPerProducer; ++i) expect += i + (1000 + i);
        check(consumed.load() == kTotal && sum.load() == expect && q.watermark() == 0,
              "T10.8 MPMC: 2 producers x 500 through bounded queue, no loss/dup");
    }

    // ============ T11. 第一批低风险修复回归 ============
    std::printf("-- T11 low-risk fixes regression --\n");
    {
        DeviceStatusCache cache;
        DeviceStatus s;
        s.state = DeviceState::ONLINE;
        s.ts = 123;
        s.metrics.v0 = 7;
        cache.publish(s);
        const DeviceStatus snap = cache.snapshot();
        check(snap.state == DeviceState::ONLINE && snap.ts == 123 &&
              snap.metrics.v0 == 7 && snap.version == 2,
              "T11.1 DeviceStatusCache publish/snapshot consistent, version=2");
        s.ts = 456;
        cache.publish(s);
        const DeviceStatus snap2 = cache.snapshot();
        check(snap2.ts == 456 && snap2.version == 4,
              "T11.2 DeviceStatusCache second publish version=4");
    }
    {
        RuntimeManager rt;
        DefaultProfileProvider prof;
        rt.init(prof.forPlatform(PlatformId::RK3568));
        InspectionOrchestrator orch;
        orch.configure(rt.profiles().orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c1; c1.type = 1; c1.presetSn = 2;
        orch.setCalibration(1, 10, c1);
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 11, c2);

        auto makeTask = [](const char* algo) {
            Json cmd = Json::object();
            cmd["message_id"] = Json("t11");
            Json tasks = Json::array();
            Json t = Json::object();
            t["taskName"] = Json("t11-task");
            t["cameraSipId"] = Json("sip");
            t["cameraChannel"] = Json("ch1");
            t["alarmUpload"] = Json("http://u");
            Json algos = Json::array(); algos.push_back(Json(algo));
            t["algos"] = algos;
            Json ps = Json::array();
            Json p = Json::object();
            p["presetId"] = Json(2);
            p["presetName"] = Json("p2");
            ps.push_back(p);
            t["presets"] = ps;
            tasks.push_back(t);
            cmd["tasks"] = tasks;
            return makeJson(std::move(cmd));
        };
        auto send = [&orch](const JsonPtr& json) {
            CommandMsg cm;
            cm.topic = topics::kCmdInspection;
            cm.json = json;
            OrchMessage om(std::move(cm));
            orch.handleNow(om);
        };

        send(makeTask("all"));
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == 2,
              "T11.3 algo=all expands both calibrated types (not snapshot) and closes with no capture unit");
        const std::size_t abortedAfterAll = orch.abortedCount();
        send(makeTask("snapshot"));
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == abortedAfterAll + 1,
              "T11.4 algo=snapshot still expands exactly one snapshot point");
    }
    {
        // 单通道采图单元按实际本地通道号绑定：channel=2 时应投到 2，而不是被下标推成 1。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch2", 2);
        YyCalibration c; c.type = 2; c.presetSn = 3;
        orch.setCalibration(2, 20, c);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        std::map<int, YyCaptureUnit*> byChannel;
        byChannel[2] = &cap;
        orch.attachInspectionUnits(byChannel, nullptr);

        Json cmd = Json::object();
        cmd["message_id"] = Json("t11-ch2");
        Json tasks = Json::array();
        Json t = Json::object();
        t["taskName"] = Json("ch2-task");
        t["cameraSipId"] = Json("sip");
        t["cameraChannel"] = Json("ch2");
        t["alarmUpload"] = Json("http://u");
        Json algos = Json::array(); algos.push_back(Json("switchvalue"));
        t["algos"] = algos;
        Json psArr = Json::array();
        Json p = Json::object(); p["presetId"] = Json(3); p["presetName"] = Json("p3");
        psArr.push_back(p);
        t["presets"] = psArr;
        tasks.push_back(t);
        cmd["tasks"] = tasks;
        CommandMsg cm;
        cm.topic = topics::kCmdInspection;
        cm.json = makeJson(std::move(cmd));
        OrchMessage om(std::move(cm));
        orch.handleNow(om);
        check(orch.phase() == InspPhase::MOVING && orch.abortedCount() == 0,
              "T11.5 channel=2 capture unit is attached under local channel 2");
        cap.stop();
    }

    // ============ T12. 第一批现场可靠性与边界 ============
    std::printf("-- T12 field reliability fixes --\n");
    {
        // 归一 snapshot task 形态：inspect_main 直接 JSON 入口据此识别 kCmdSnapshot（无需 presets）。
        YongYaoCodec sc;
        Message sm;
        sc.feed(toBytes("{\"event\":\"/snapshot_task_config\",\"message_id\":\"t12-snap\","
                        "\"task_config\":[{\"task_name\":1,\"upload_url\":\"http://u/s\"}]}"));
        const bool dec = sc.decode(sm) && sm.payload.topic == topics::kCmdSnapshot &&
                         sm.payload.json && sm.payload.json->at("tasks").isArray() &&
                         sm.payload.json->at("tasks").size() == 1;
        const bool shapeOk = [&]() {
            if (!sm.payload.json) return false;
            Json tasks = sm.payload.json->at("tasks");
            if (!tasks.isArray() || tasks.size() != 1) return false;
            Json t0 = tasks[0];
            return t0.has("uploadUrl") && !t0.has("presets") && !t0.has("alarmUpload");
        }();
        check(dec && shapeOk,
              "T12.0 normalized snapshot task carries uploadUrl without presets/alarmUpload");
    }
    {
        // 能力校验：supportedTypes 不含的标定类型在 route 展开时过滤，不生成假“未检出”。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        auto makeTask = [](const char* msgId, const char* taskName, const char* algo) {
            Json cmd = Json::object();
            cmd["message_id"] = Json(msgId);
            Json tasks = Json::array();
            Json t = Json::object();
            t["taskName"] = Json(taskName);
            t["cameraSipId"] = Json("sip");
            t["cameraChannel"] = Json("ch1");
            t["alarmUpload"] = Json("http://u");
            Json algos = Json::array(); algos.push_back(Json(algo));
            t["algos"] = algos;
            Json psArr = Json::array();
            Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
            psArr.push_back(p);
            t["presets"] = psArr;
            tasks.push_back(t);
            cmd["tasks"] = tasks;
            return makeJson(std::move(cmd));
        };
        auto send = [](InspectionOrchestrator& orch, const JsonPtr& json) {
            CommandMsg cm;
            cm.topic = topics::kCmdInspection;
            cm.json = json;
            OrchMessage om(std::move(cm));
            orch.handleNow(om);
        };

        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c1; c1.type = 1; c1.presetSn = 2;
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 10, c1);
        orch.setCalibration(1, 11, c2);
        orch.setSupportedTypes(1u << 2);                 // 只支持开关(type2)
        send(orch, makeTask("t12-cap-all", "task", "all"));
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == 1,
              "T12.1 capability filter drops unsupported type1 point, keeps supported type2");
        const std::size_t aborted1 = orch.abortedCount();
        send(orch, makeTask("t12-cap-unsup", "task", "meterreading"));
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == aborted1 &&
              orch.processedCount() == 0,
              "T12.2 task asking only unsupported type produces no points and no false verdict");
        orch.stop();
    }
    {
        // 推理失败与正常未检出分离：整帧失败全跳过；部分失败只跳过受影响类型。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c1; c1.type = 1; c1.presetSn = 2;
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 10, c1);
        orch.setCalibration(1, 11, c2);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        orch.attachInspectionUnits(&cap, nullptr);       // 不启动采图：让 route 保持在途以注入识别事件
        MessageBus bus;
        ReportPipeline rp;
        rp.init(rt, &bus, nullptr, nullptr);
        orch.setReportUnit(&rp.reportUnit);

        auto sendTask = [&orch](const char* msgId, const char* taskName) {
            Json cmd = Json::object();
            cmd["message_id"] = Json(msgId);
            Json tasks = Json::array();
            Json t = Json::object();
            t["taskName"] = Json(taskName);
            t["cameraSipId"] = Json("sip");
            t["cameraChannel"] = Json("ch1");
            t["alarmUpload"] = Json("http://u");
            Json algos = Json::array(); algos.push_back(Json("all"));
            t["algos"] = algos;
            Json psArr = Json::array();
            Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
            psArr.push_back(p);
            t["presets"] = psArr;
            tasks.push_back(t);
            cmd["tasks"] = tasks;
            CommandMsg cm;
            cm.topic = topics::kCmdInspection;
            cm.json = makeJson(std::move(cmd));
            OrchMessage om(std::move(cm));
            orch.handleNow(om);
        };

        sendTask("t12-fail", "task");
        check(orch.phase() == InspPhase::MOVING && orch.progress().total == 2,
              "T12.3 route stays active before injected failure event");
        RecognizedEvent failEv;
        failEv.routeId = "t12-fail#ch1#task";
        failEv.channel = 1;
        failEv.presetSn = 2;
        failEv.status = InferenceStatus::ExecutionFailed;   // failedTypeMask=0 -> 整帧不可用
        OrchMessage failMsg(std::move(failEv));
        orch.handleNow(failMsg);
        check(orch.phase() == InspPhase::DONE && orch.reportCount() == 0 &&
              orch.processedCount() == 0 && orch.progress().skipped == 2,
              "T12.4 ExecutionFailed skips all points without 'not detected' platform reports");

        sendTask("t12-part", "task");
        RecognizedEvent partEv;
        partEv.routeId = "t12-part#ch1#task";
        partEv.channel = 1;
        partEv.presetSn = 2;
        partEv.status = InferenceStatus::PartialFailure;
        partEv.failedTypeMask = 1u << 1;                    // 指针/type1 失败，type2 仍有效
        OrchMessage partMsg(std::move(partEv));
        orch.handleNow(partMsg);
        rp.reportUnit.waitIdle(2000);
        check(orch.phase() == InspPhase::DONE && orch.progress().skipped == 1 &&
              orch.processedCount() == 1 && orch.reportCount() == 1,
              "T12.5 PartialFailure skips only failed type1 and still judges type2");

        orch.requestStop();
        cap.stop();
        orch.stop();
        rp.stop();
    }
    {
        // 停止屏障：start 已入队但未处理时 requestStop，旧 start 作废；stop 后新 start 仍可执行。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 11, c2);
        auto makeMsg = [](const char* msgId, const char* taskName) {
            Json cmd = Json::object();
            cmd["message_id"] = Json(msgId);
            Json tasks = Json::array();
            Json t = Json::object();
            t["taskName"] = Json(taskName);
            t["cameraSipId"] = Json("sip");
            t["cameraChannel"] = Json("ch1");
            t["alarmUpload"] = Json("http://u");
            Json algos = Json::array(); algos.push_back(Json("switchvalue"));
            t["algos"] = algos;
            Json psArr = Json::array();
            Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
            psArr.push_back(p);
            t["presets"] = psArr;
            tasks.push_back(t);
            cmd["tasks"] = tasks;
            Message m;
            m.type = MsgType::COMMAND;
            m.payload.topic = topics::kCmdInspection;
            m.payload.json = makeJson(std::move(cmd));
            return m;
        };
        const Message oldStart = makeMsg("bar-old", "task");
        orch.submit(oldStart);
        orch.requestStop();                              // 在编排线程处理前停止
        orch.start();
        std::this_thread::sleep_for(150ms);
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == 0 &&
              orch.progress().total == 0,
              "T12.6 queued start submitted before stop is ignored by stop barrier");

        const Message newStart = makeMsg("bar-new", "task");
        orch.submit(newStart);
        bool closed = false;
        for (int i = 0; i < 40; ++i) {
            if (orch.abortedCount() == 1 && orch.phase() == InspPhase::DONE) { closed = true; break; }
            std::this_thread::sleep_for(50ms);
        }
        check(closed, "T12.7 start submitted after stop still executes and closes");
        orch.stop();
    }
    {
        // 异步图片上传：worker 阻塞在网络调用时，采图任务仍能很快收口；帧已复制为请求自有字节。
        MessageBus bus;
        DeviceManager devices;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7122; dc.type = DeviceType::NVR; dc.name = "nvr-async";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        const DeviceId camId = dc.id;
        devices.registerDevice(std::move(dev));
        DeviceControlService control; control.attach(&devices);

        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        YyCaptureUnit capUnit;
        capUnit.configure(ps.stream);
        capUnit.init(rt);
        YyInferUnit infUnit;
        infUnit.configure(ps.detect);
        infUnit.init(rt);
        HikConfig hc; hc.dwellMs = 20;
        MockInspector ins;
        capUnit.attach(&devices, &control, camId, &raw->pool(), hc, &orch);
        infUnit.attach(&raw->pool(), &ins, &orch);
        orch.attach(rt, nullptr, &bus, nullptr);
        orch.attachInspectionUnits(&capUnit, &infUnit);
        orch.setChannelMap("ch1", 1);
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 2, c2);
        BlockingUploader blocking;
        orch.setUploadDefaults("", "");                 // 任务自带 uploadUrl 时即使默认地址为空也要上传
        ReportPipeline rp;
        rp.init(rt, &bus, &blocking, nullptr);
        orch.setReportUnit(&rp.reportUnit);

        capUnit.start();
        infUnit.start();
        rp.uploadWorker.start();
        rp.reportUnit.start();
        orch.start();

        Json sc = Json::object();
        sc["message_id"] = Json("t12-async");
        Json tasks = Json::array();
        Json st = Json::object();
        st["taskName"] = Json("snap");
        st["cameraSipId"] = Json("sip");
        st["cameraChannel"] = Json("ch1");
        st["uploadUrl"] = Json("http://snap.test/upload");
        tasks.push_back(st);
        sc["tasks"] = tasks;
        Message msg;
        msg.type = MsgType::COMMAND;
        msg.payload.topic = topics::kCmdSnapshot;
        msg.payload.json = makeJson(std::move(sc));
        orch.submit(msg);

        const bool entered = blocking.waitEntered(3000);
        bool done = false;
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            if (orch.phase() == InspPhase::DONE) { done = true; break; }
            std::this_thread::sleep_for(20ms);
        }
        check(entered && done && orch.processedCount() == 1 &&
              blocking.completed() == 0 && blocking.lastLen() > 0 &&
              rp.uploadWorker.successCount() == 0 && raw->pool().inUse() == 0,
              "T12.8 async upload: capture task closes while uploader blocked; frame released, JPEG owns bytes");
        blocking.release();
        check(rp.waitIdle(2000) && blocking.completed() == 1 &&
              rp.uploadWorker.successCount() == 1,
              "T12.9 upload worker completes later and records success");

        orch.requestStop();
        capUnit.stop();
        infUnit.stop();
        orch.stop();
        rp.stop();
    }
    {
        // 报告 egress 字节预算：16MiB 总预算，超出时淘汰最旧并累计 dropped。
        PresentationLayer layer;
        AuthService auth;
        layer.init(JsonPtr{}, nullptr, &auth);
        RecordingHttpClient http;
        layer.setHttpClient(&http);
        Json big = Json::object();
        big["x"] = Json(std::string(9u * 1024u * 1024u, 'a'));
        Message m;
        m.type = MsgType::EVENT;
        m.payload.topic = topics::kEvtInspectionReport;
        m.payload.json = makeJson(std::move(big));
        layer.enqueueEgress(m);
        layer.enqueueEgress(m);
        check(PresentationLayer::egressByteCapacity() == 16u * 1024u * 1024u &&
              layer.egressDropped() == 1 &&
              layer.egressQueuedBytes() <= PresentationLayer::egressByteCapacity() &&
              layer.egressQueuedBytes() >= 9u * 1024u * 1024u,
              "T12.10 egress mailbox enforces 16MiB byte budget and drops oldest report");
        layer.stop();
        check(layer.egressQueuedBytes() == 0,
              "T12.11 egress stop drains queue and resets byte accounting");
    }

    {
        // 队列拒绝/丢弃必须把 route 收口，不能因事件丢失永远卡在 MOVING。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c1; c1.type = 1; c1.presetSn = 2;
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 10, c1);
        orch.setCalibration(1, 11, c2);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        orch.attachInspectionUnits(&cap, nullptr);
        auto sendTask = [&orch](const char* msgId, const char* taskName) {
            Json cmd = Json::object();
            cmd["message_id"] = Json(msgId);
            Json tasks = Json::array();
            Json t = Json::object();
            t["taskName"] = Json(taskName);
            t["cameraSipId"] = Json("sip");
            t["cameraChannel"] = Json("ch1");
            t["alarmUpload"] = Json("http://u");
            Json algos = Json::array(); algos.push_back(Json("all"));
            t["algos"] = algos;
            Json psArr = Json::array();
            Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
            psArr.push_back(p);
            t["presets"] = psArr;
            tasks.push_back(t);
            cmd["tasks"] = tasks;
            CommandMsg cm;
            cm.topic = topics::kCmdInspection;
            cm.json = makeJson(std::move(cmd));
            OrchMessage om(std::move(cm));
            orch.handleNow(om);
        };

        sendTask("t12-drop-cap", "task");
        orch.onCapturedDropped("t12-drop-cap#ch1#task", 2);
        check(orch.phase() == InspPhase::DONE && orch.progress().skipped == 2 &&
              orch.reportCount() == 0 && orch.abortedCount() == 0,
              "T12.12 captured event drop closes route via skipped accounting");

        sendTask("t12-drop-inf", "task");
        orch.onRecognizedDropped("t12-drop-inf#ch1#task", 2);
        check(orch.phase() == InspPhase::DONE && orch.progress().skipped == 2 &&
              orch.reportCount() == 0,
              "T12.13 recognized event drop closes route via skipped accounting");

        sendTask("t12-drop-route", "task");
        orch.onRouteDropped("t12-drop-route#ch1#task");
        check(orch.phase() == InspPhase::DONE && orch.abortedCount() == 2 &&
              orch.progress().skipped == 2,
              "T12.14 dropped capture RunRequest closes route via aborted/skipped accounting");

        orch.requestStop();
        cap.stop();
        orch.stop();
    }

    // ============ T13. 架构演进: ReportUnit / UploadWorker / FrameLease ============
    std::printf("-- T13 ReportUnit + UploadWorker + FrameLease --\n");
    {
        // 13.1-13.5 一帧 + 全部业务点：encodeBatch 只调一次、无框点共享 plain、命中点独立画框、
        //           静默上传共享同一份拷贝的原始 JPEG、帧在处理后释放。
        FrameBlockPool pool(4, 256);
        FrameHandle fh;
        const bool acq = pool.acquire(fh);
        const std::uint8_t jpeg[] = {0xFF, 0xD8, 0xFF, 0xD9};
        if (acq) {
            std::memcpy(pool.map(fh), jpeg, sizeof(jpeg));
            FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(jpeg);
            fm.width = 2; fm.height = 2; fm.tsMs = 1764490980000LL;
            pool.setMeta(fh, fm);
        }

        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        MessageBus bus;
        std::mutex reportsMtx;
        std::vector<JsonPtr> reports;
        bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) {
            std::lock_guard<std::mutex> lk(reportsMtx);
            reports.push_back(m.payload.json);
        });
        RecordingUploader up;
        CountingBatchEncoder enc;
        ReportPipeline rp;
        rp.init(rt, &bus, &up, &enc);

        ReportRequest req;
        req.meta.taskName = "t13"; req.meta.sipId = "sip"; req.meta.channel = "ch1";
        req.meta.localChannel = 1; req.meta.presetSn = 2; req.meta.totalPoints = 5;
        req.meta.alarmUpload = "http://platform.test/report"; req.meta.token = "tok13";
        req.meta.silentUploadUrl = "http://silent.test/upload";
        req.frame = FrameLease(&pool, fh);

        ReportPointVerdict p1;
        p1.busId = 2; p1.name = "p2"; p1.calType = 2;
        p1.verdict.hasBox = true; p1.verdict.bx1 = 1; p1.verdict.by1 = 2;
        p1.verdict.bx2 = 3; p1.verdict.by2 = 4; p1.verdict.alarmType = "SwitchValue";
        p1.verdict.alarmDesc = "hit"; p1.toPlatform = true; p1.platformSeq = 1;
        req.points.push_back(std::move(p1));
        for (int seq = 2; seq <= 3; ++seq) {
            ReportPointVerdict p;
            p.busId = seq; p.name = "p"; p.calType = 2;
            p.verdict.alarmType = "SwitchValue"; p.toPlatform = true; p.platformSeq = seq;
            req.points.push_back(std::move(p));
        }
        for (int seq = 4; seq <= 5; ++seq) {
            ReportPointVerdict p;
            p.busId = seq; p.name = "p"; p.calType = 2;
            p.verdict.detected = true; p.verdict.confidence = 0.45f + 0.1f * (seq - 4);
            p.verdict.alarmDesc = "maybe" + std::to_string(seq);
            p.toOurs = true; p.silentText = p.verdict.alarmDesc;
            req.points.push_back(std::move(p));
        }

        const bool accepted = rp.reportUnit.submit(std::move(req));
        const bool idle = rp.waitIdle(3000);
        check(acq && accepted && idle && enc.batchCalls.load() == 1 &&
              enc.needPlainLast.load() == 1 && enc.boxCountLast.load() == 1,
              "T13.1 ReportUnit batch-encodes a frame once for all points (1 plain + 1 boxed)");
        check(reports.size() == 3 && enc.batchCalls.load() == 1,
              "T13.2 all platform points under the frame share the single encode batch");
        std::string imgBoxed, imgPlain2, imgPlain3, alarmType;
        {
            std::lock_guard<std::mutex> lk(reportsMtx);
            for (const auto& rep : reports) {
                const int seq = (*rep)["preset_task_success"].asInt(0);
                const std::string img = (*rep)["result"][0].at("image").asString("");
                if (seq == 1) {
                    imgBoxed = img;
                    alarmType = (*rep)["result"][0]["alarm_item"][0]["alarm_type"].asString("");
                }
                if (seq == 2) imgPlain2 = img;
                if (seq == 3) imgPlain3 = img;
            }
        }
        check(imgBoxed == "BOX:hit" && imgPlain2 == "PLAIN_IMG" && imgPlain3 == "PLAIN_IMG" &&
              alarmType == "SwitchValue",
              "T13.3 boxed point uses cloned canvas, no-box points share one plain base64");
        check(up.countKind(ImageUploadKind::SILENT) == 2 &&
              up.findKind(ImageUploadKind::SILENT, 2) != nullptr &&
              up.findKind(ImageUploadKind::SILENT, 2)->len == sizeof(jpeg) &&
              up.findKind(ImageUploadKind::SILENT, 2)->resultText == "maybe4",
              "T13.4 silent uploads share one copied original JPEG without touching frame pool");
        check(pool.inUse() == 0 && rp.reportUnit.requestsQueued() == 1 &&
              rp.reportUnit.requestsProcessed() == 1 && rp.reportUnit.requestsDropped() == 0 &&
              rp.reportUnit.reportsGenerated() == 3 && rp.reportUnit.encodeFailed() == 0 &&
              rp.reportUnit.uploadRequestsQueued() == 2 &&
              rp.reportUnit.uploadRequestsRejected() == 0,
              "T13.5 ReportUnit releases frame early and publishes separate report/upload metrics");
        rp.stop();
    }
    {
        // 13.6-13.8 ReportUnit 有界队列满时拒绝入队并立即归还该请求的 FrameLease。
        FrameBlockPool pool(4, 128);
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        UnitProfile qp = ps.orchestrator;
        qp.queue.capacity = 1;
        qp.queue.drop = DropPolicy::REJECT;
        GatedBatchEncoder gated;
        ReportUnit ru;
        ru.configure(qp);
        ru.init(rt);
        ru.setImageEncoder(&gated);

        auto makeReq = [&](int seq) {
            ReportRequest r;
            r.meta.taskName = "q"; r.meta.sipId = "sip"; r.meta.channel = "ch1";
            r.meta.presetSn = 2; r.meta.totalPoints = 1; r.meta.alarmUpload = "http://u";
            FrameHandle h;
            if (pool.acquire(h)) {
                const std::uint8_t j[] = {0xFF, 0xD8, 0xFF, 0xD9};
                std::memcpy(pool.map(h), j, sizeof(j));
                FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(j);
                fm.tsMs = 1764490980000LL; pool.setMeta(h, fm);
                r.frame = FrameLease(&pool, h);
            }
            ReportPointVerdict v;
            v.busId = seq; v.name = "p"; v.calType = 2; v.verdict.alarmType = "X";
            v.toPlatform = true; v.platformSeq = seq;
            r.points.push_back(std::move(v));
            return r;
        };

        const bool ok1 = ru.submit(makeReq(1));
        const bool entered = gated.waitEntered(2000);
        const bool ok2 = ru.submit(makeReq(2));
        const bool ok3 = ru.submit(makeReq(3));
        check(ok1 && entered && ok2 && !ok3,
              "T13.6 bounded ReportUnit queue accepts active+1 queued, rejects overflow");
        check(pool.inUse() == 2,
              "T13.7 rejected ReportUnit submit releases its frame lease immediately");
        gated.release();
        const bool drained = ru.waitIdle(3000);
        check(drained && pool.inUse() == 0 && ru.requestsQueued() == 2 &&
              ru.requestsProcessed() == 2 && ru.requestsDropped() == 1 &&
              ru.pendingCount() == 0,
              "T13.8 ReportUnit drains queued requests, releases all frames, accounts rejection");
        ru.stop();
    }
    {
        // 13.9-13.10 Orchestrator 提交 ReportUnit 失败：判定点回滚为 skipped，不虚增 processed/reportCount，帧归还。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3568);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        YyCalibration c1; c1.type = 1; c1.presetSn = 2;
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 10, c1);
        orch.setCalibration(1, 11, c2);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        orch.attachInspectionUnits(&cap, nullptr);   // 无 ReportUnit，提交必然失败

        Json cmd = Json::object();
        cmd["message_id"] = Json("t13-submit");
        Json tasks = Json::array();
        Json t = Json::object();
        t["taskName"] = Json("task"); t["cameraSipId"] = Json("sip");
        t["cameraChannel"] = Json("ch1"); t["alarmUpload"] = Json("http://u");
        Json algos = Json::array(); algos.push_back(Json("all")); t["algos"] = algos;
        Json psArr = Json::array();
        Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
        psArr.push_back(p); t["presets"] = psArr; tasks.push_back(t); cmd["tasks"] = tasks;
        CommandMsg cm; cm.topic = topics::kCmdInspection; cm.json = makeJson(std::move(cmd));
        OrchMessage om(std::move(cm));
        orch.handleNow(om);

        FrameBlockPool pool(2, 128);
        FrameHandle h;
        const bool gotFrame = pool.acquire(h);
        if (gotFrame) {
            const std::uint8_t j[] = {0xFF, 0xD8, 0xFF, 0xD9};
            std::memcpy(pool.map(h), j, sizeof(j));
            FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(j);
            fm.tsMs = 1764490980000LL; pool.setMeta(h, fm);
        }
        RecognizedEvent ev;
        ev.routeId = "t13-submit#ch1#task"; ev.channel = 1; ev.presetSn = 2;
        ev.status = InferenceStatus::Success;
        ev.frame = FrameLease(&pool, h);
        OrchMessage evMsg(std::move(ev));
        orch.handleNow(evMsg);
        check(gotFrame && orch.phase() == InspPhase::DONE && orch.progress().skipped == 2 &&
              orch.processedCount() == 0 && orch.reportCount() == 0 && pool.inUse() == 0,
              "T13.9 report submit failure rolls judged points back to skipped and releases frame");
        orch.requestStop();
        cap.stop();
        orch.stop();
    }
    {
        // 13.11-13.13 普通巡检里的 snapshotOnly 点：经 ReportUnit 生成平台 Snapshot 截图报告 + 原图上传一次。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        MessageBus bus;
        std::mutex reportsMtx;
        std::vector<JsonPtr> reports;
        bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) {
            std::lock_guard<std::mutex> lk(reportsMtx);
            reports.push_back(m.payload.json);
        });
        RecordingUploader up;
        CountingBatchEncoder enc;
        ReportPipeline rp;
        rp.init(rt, &bus, &up, &enc);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setReportUnit(&rp.reportUnit);
        orch.setUploadDefaults("http://inspect.test/upload", "");
        orch.setChannelMap("ch1", 1);
        YyCalibration c2; c2.type = 2; c2.presetSn = 2;
        orch.setCalibration(1, 2, c2);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        orch.attachInspectionUnits(&cap, nullptr);   // 不启动采图, 手动注入 CapturedEvent

        Json cmd = Json::object();
        cmd["message_id"] = Json("t13-snap");
        Json tasks = Json::array();
        Json t = Json::object();
        t["taskName"] = Json("task"); t["cameraSipId"] = Json("sip");
        t["cameraChannel"] = Json("ch1"); t["alarmUpload"] = Json("http://platform.test/report");
        Json algos = Json::array(); algos.push_back(Json("snapshot")); t["algos"] = algos;
        Json psArr = Json::array();
        Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
        psArr.push_back(p); t["presets"] = psArr; tasks.push_back(t); cmd["tasks"] = tasks;
        CommandMsg cm; cm.topic = topics::kCmdInspection; cm.json = makeJson(std::move(cmd));
        OrchMessage om(std::move(cm));
        orch.handleNow(om);

        FrameBlockPool pool(2, 256);
        FrameHandle h;
        const bool gotFrame = pool.acquire(h);
        if (gotFrame) {
            const std::uint8_t j[] = {0xFF, 0xD8, 0xFF, 0xD9};
            std::memcpy(pool.map(h), j, sizeof(j));
            FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(j);
            fm.tsMs = 1764490980000LL; pool.setMeta(h, fm);
        }
        CapturedEvent cev;
        cev.routeId = "t13-snap#ch1#task"; cev.channel = 1; cev.presetSn = 2;
        cev.ok = true; cev.frame = FrameLease(&pool, h);
        OrchMessage cmsg(std::move(cev));
        orch.handleNow(cmsg);
        const bool idle = rp.waitIdle(3000);
        check(gotFrame && idle && orch.phase() == InspPhase::DONE &&
              orch.processedCount() == 1 && orch.reportCount() == 1 &&
              orch.progress().skipped == 0,
              "T13.10 snapshotOnly point accepted by ReportUnit and closes route");
        std::string alarmType, img;
        {
            std::lock_guard<std::mutex> lk(reportsMtx);
            if (reports.size() == 1 && (*reports[0])["result"].isArray() &&
                (*reports[0])["result"].size() > 0) {
                alarmType = (*reports[0])["result"][0]["alarm_item"][0]["alarm_type"].asString("");
                img = (*reports[0])["result"][0].at("image").asString("");
            }
        }
        const auto* upRec = up.findKind(ImageUploadKind::INSPECTION, 2);
        check(reports.size() == 1 && alarmType == "Snapshot" && img == "PLAIN_IMG" &&
              enc.batchCalls.load() == 1 && enc.needPlainLast.load() == 1 &&
              enc.boxCountLast.load() == 0 && pool.inUse() == 0,
              "T13.11 snapshotOnly generates platform screenshot report from one plain encode");
        check(upRec && upRec->url == "http://inspect.test/upload" &&
              upRec->len == 4 && up.countKind(ImageUploadKind::INSPECTION) == 1,
              "T13.12 snapshotOnly uploads frame original once and releases frame lease");
        orch.requestStop();
        cap.stop();
        orch.stop();
        rp.stop();
    }
    {
        // 13.13-13.14 UploadWorker 生命周期：stop 取消未发队列项、等待在途上传结束、stop 后拒绝新请求。
        UploadWorker worker;
        worker.setLimits(1, 1024 * 1024);
        BlockingUploader blocking;
        worker.setUploader(&blocking);
        auto makeUpload = []() {
            ImageUploadRequest r;
            const std::uint8_t bytes[16] = {0xFF, 0xD8, 0xFF, 0xD9};
            r.setJpegCopy(bytes, sizeof(bytes));
            r.url = "http://upload.test";
            r.channel = "1"; r.presetSn = 2;
            return r;
        };
        const bool started = worker.start();
        const bool first = worker.submit(makeUpload());
        const bool entered = blocking.waitEntered(2000);
        const bool second = worker.submit(makeUpload());
        const bool third = worker.submit(makeUpload());
        check(started && first && entered && second && !third &&
              worker.droppedCount() == 1 && worker.queuedCount() == 1,
              "T13.13 UploadWorker bounds queued count and rejects overflow");
        const UnitMetrics uploadQ = worker.metrics();
        check(uploadQ.queue.capacity == 1 && uploadQ.queue.accepted == 2 &&
              uploadQ.queue.rejected == 1 && uploadQ.queue.evicted == 0 &&
              uploadQ.queue.current == 1 && uploadQ.queue.peak == 1 &&
              uploadQ.queue.bytesCapacity == 1024 * 1024 &&
              uploadQ.queue.bytesCurrent == 16,
              "T13.14 UploadWorker exposes queue count/bytes/accept/reject metrics");
        std::thread stopper([&] { worker.stop(); });
        const bool cancelled = waitUntil([&] { return worker.droppedCount() == 2; }, 2000);
        blocking.release();
        stopper.join();
        check(cancelled && blocking.completed() == 1 && worker.successCount() == 1 &&
              worker.droppedCount() == 2 && !worker.submit(makeUpload()),
              "T13.15 UploadWorker stop cancels queued, joins in-flight, rejects after stop");
        const UnitMetrics uploadDone = worker.metrics();
        check(uploadDone.queue.cancelled == 1 && uploadDone.queue.current == 0 &&
              uploadDone.queue.dequeued == 1 &&
              uploadDone.queue.waitTotalUs >= 0 && uploadDone.queue.waitMaxUs >= 0 &&
              uploadDone.processed == 1 && uploadDone.completed == 1 &&
              uploadDone.failed == 0 && uploadDone.maxProcessUs > 0,
              "T13.16 UploadWorker records cancelled/wait/upload duration metrics");
    }

    // ============ T14. 第一步观测：统一 Unit 耗时 + 队列快照 + 汇总 ============
    std::printf("-- T14 Unified unit metrics + queue metrics --\n");
    {
        // 14.1-14.2 REJECT 队列：容量/峰值/接受/拒绝 + 出队等待。
        BoundedQueue<int> q(2, DropPolicy::REJECT);
        const QueueMetrics q0 = q.metrics();
        check(q0.capacity == 2 && q0.current == 0 && q0.peak == 0 &&
              q0.accepted == 0 && q0.rejected == 0 && q0.evicted == 0,
              "T14.0 initial queue metrics snapshot");
        const bool p1 = q.tryPush(1);
        const bool p2 = q.tryPush(2);
        const bool p3 = q.tryPush(3);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        int v = 0;
        const bool popped = q.waitPop(v, 0);
        const QueueMetrics q1 = q.metrics();
        check(p1 && p2 && !p3 && popped && v == 1 && q1.capacity == 2 &&
              q1.current == 1 && q1.peak == 2 && q1.accepted == 2 &&
              q1.rejected == 1 && q1.evicted == 0 && q1.dequeued == 1 &&
              q1.waitTotalUs > 0 && q1.waitMaxUs > 0,
              "T14.1 REJECT queue tracks peak/accepted/rejected/dequeue-wait");
    }
    {
        // 14.3 DISCARD_OLDEST：旧项淘汰计 evicted，新项仍计入 accepted。
        BoundedQueue<int> q(2, DropPolicy::DISCARD_OLDEST);
        int hookCalls = 0;
        q.setDiscardHook([&](int&) { ++hookCalls; });
        (void)q.tryPush(1);
        (void)q.tryPush(2);
        const bool p3 = q.tryPush(3);
        const QueueMetrics m = q.metrics();
        check(p3 && hookCalls == 1 && m.accepted == 3 && m.evicted == 1 &&
              m.rejected == 0 && m.current == 2 && m.peak == 2,
              "T14.2 DISCARD_OLDEST queue counts evicted separately from accepted");
    }
    {
        // 14.4 DISCARD_NEWEST：新项拒绝计 rejected，不触发 discard hook。
        BoundedQueue<int> q(1, DropPolicy::DISCARD_NEWEST);
        int hookCalls = 0;
        q.setDiscardHook([&](int&) { ++hookCalls; });
        const bool p1 = q.tryPush(1);
        const bool p2 = q.tryPush(2);
        const QueueMetrics m = q.metrics();
        check(p1 && !p2 && hookCalls == 0 && m.accepted == 1 &&
              m.rejected == 1 && m.evicted == 0 && m.current == 1 && m.peak == 1,
              "T14.3 DISCARD_NEWEST queue counts rejected without eviction");
    }
    {
        // 14.5-14.6 TypedUnitBase / WorkerUnitBase 统一统计 handleNow 次数与耗时。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);

        MetricsTypedUnit typed;
        typed.configure(ps.stream);
        typed.init(rt);
        check(typed.start() > 0, "T14.4 TypedUnitBase start for metrics");
        (void)typed.post(1);
        (void)typed.post(2);
        const bool typedDone = waitUntil([&] { return typed.metrics().processed == 2; }, 3000);
        const UnitMetrics tm = typed.metrics();
        check(typedDone && tm.completed == 2 && tm.failed == 0 &&
              tm.totalProcessUs > 0 && tm.maxProcessUs > 0 &&
              tm.queue.accepted == 2 && tm.queue.dequeued == 2 &&
              tm.queue.current == 0 && tm.queue.peak >= 1,
              "T14.5 TypedUnitBase records handleNow count/duration and queue metrics");
        typed.stop();

        MetricsWorkerUnit worker;
        worker.configure(ps.control);
        worker.init(rt);
        check(worker.start() > 0, "T14.6 WorkerUnitBase start for metrics");
        Task task;
        task.id = 1;
        worker.post(task);
        const bool workerDone = waitUntil([&] { return worker.metrics().processed == 1; }, 3000);
        const UnitMetrics wm = worker.metrics();
        check(workerDone && wm.completed == 1 && wm.failed == 0 &&
              wm.totalProcessUs > 0 && wm.maxProcessUs > 0 &&
              wm.queue.accepted == 1 && wm.queue.dequeued == 1 &&
              wm.queue.current == 0,
              "T14.7 WorkerUnitBase records handleNow count/duration and queue metrics");
        worker.stop();
    }
    {
        // 14.8 MetricsCollector 汇总/格式化（显式注册、同名 source 去重、文本可读）。
        struct FakeSource final : IMetricsSource {
            UnitMetrics m;
            UnitMetrics metrics() const override { return m; }
        };
        FakeSource s1, s2;
        s1.m.queue.capacity = 32;
        s1.m.queue.current = 2;
        s1.m.queue.peak = 5;
        s1.m.queue.accepted = 120;
        s1.m.queue.rejected = 1;
        s1.m.queue.dequeued = 118;
        s1.m.queue.waitTotalUs = 150000;
        s1.m.queue.waitMaxUs = 9000;
        s1.m.processed = 118;
        s1.m.completed = 117;
        s1.m.failed = 1;
        s1.m.totalProcessUs = 450000;
        s1.m.maxProcessUs = 90000;
        s2.m.queue.capacity = 16;
        s2.m.queue.rejected = 2;
        MetricsCollector collector;
        collector.add("capture-1", &s1);
        collector.add("infer", &s2);
        collector.add("capture", &s1);            // 同 source 更新名称，不重复登记
        const auto rows = collector.snapshot();
        const std::string text = collector.format();
        check(rows.size() == 2 && rows[0].name == "capture" &&
              rows[1].name == "infer" &&
              contains(text, "HARBOR RUNTIME METRICS") &&
              contains(text, "[capture]") && contains(text, "Queue:   2/32 (peak 5)") &&
              contains(text, "Rejected: 1") &&
              contains(text, "Wait:    avg 1.27 ms") &&
              contains(text, "Process: avg 3.81 ms") &&
              contains(text, "Completed: 117") && contains(text, "Failed: 1") &&
              contains(text, "[infer]") && contains(text, "Rejected: 2"),
              "T14.8 MetricsCollector aggregates sources and formats metrics table");
    }

    // ============ T15. 第二步观测：内部阶段细分(StageStats/StageTimer/各单元打点) ============
    std::printf("-- T15 Stage-level metrics --\n");
    {
        // 15.0-15.1 StageStats 累加与 StageMetrics 格式化输出。
        StageStats stats{"decode", "meter"};
        {
            StageTimer t(stats, 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        stats.record(0, 123);
        stats.record(1, 456);
        std::vector<StageMetrics> rows;
        stats.fill(rows);
        check(rows.size() == 2 && rows[0].name == "decode" && rows[0].count == 2 &&
              rows[0].totalUs > 0 && rows[0].maxUs >= 1000 &&
              rows[1].name == "meter" && rows[1].count == 1 &&
              rows[1].totalUs == 456 && rows[1].maxUs == 456,
              "T15.0 StageStats accumulates count/total/max and StageTimer records scope duration");

        struct StageSource final : IMetricsSource {
            UnitMetrics m;
            UnitMetrics metrics() const override { return m; }
        };
        StageSource src;
        src.m.processed = 1; src.m.completed = 1; src.m.totalProcessUs = 1000;
        src.m.stages.push_back(StageMetrics{"decode", 2, 2000, 1200});
        MetricsCollector col;
        col.add("infer", &src);
        const std::string text = col.format();
        check(contains(text, "Stages:") && contains(text, "decode") &&
              contains(text, "avg 1.00 ms") && contains(text, "max 1.20 ms") &&
              contains(text, "n=2"),
              "T15.1 MetricsCollector formats per-stage avg/max/count under unit");
    }
    {
        // 15.2 采图单元：一次预置位抓拍的 ptz/dwell/snapshot/clarity/ecc/preset 全部打点并并入 [capture]。
        DeviceManager reg;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7101; dc.type = DeviceType::NVR; dc.name = "stage-nvr";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        const DeviceId id = dc.id;
        reg.registerDevice(std::move(dev));
        DeviceControlService ctl;
        ctl.attach(&reg);
        HikConfig cfg;
        cfg.dwellMs = 5;
        SleepyClarity clarity;
        SleepyOffset offset;

        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        cap.attach(&reg, &ctl, id, &raw->pool(), cfg, nullptr, &offset, &clarity);
        check(cap.start() > 0, "T15.2a capture unit starts for stage metrics");

        RunRequest req;
        req.epoch = 0;
        req.routeId = "t15-capture";
        req.channel = 1;
        InspectionPreset preset;
        preset.presetSn = 2;
        preset.standardImg = "std.jpg";
        InspectionPoint pt;
        pt.busId = 2;
        pt.name = "p2";
        preset.points.push_back(pt);
        req.presets.push_back(std::move(preset));
        const bool posted = (cap.post(std::move(req)) == 0);
        const bool done = waitUntil([&] { return cap.metrics().processed >= 1; }, 3000);
        const UnitMetrics cm = cap.metrics();
        const StageMetrics* sPreset = findStage(cm, "preset");
        const StageMetrics* sPtz = findStage(cm, "ptz");
        const StageMetrics* sDwell = findStage(cm, "dwell");
        const StageMetrics* sSnap = findStage(cm, "snapshot");
        const StageMetrics* sClarity = findStage(cm, "clarity");
        const StageMetrics* sEcc = findStage(cm, "ecc");
        check(posted && done && cm.completed == 1 && cm.failed == 0 &&
              sPreset && sPtz && sDwell && sSnap && sClarity && sEcc &&
              sPreset->count == 1 && sPtz->count == 1 && sDwell->count == 1 &&
              sSnap->count == 1 && sClarity->count == 1 && sEcc->count == 1 &&
              sPreset->totalUs > 0 && sDwell->totalUs > 0 &&
              sClarity->totalUs >= 1000 && sEcc->totalUs >= 1000 &&
              raw->pool().inUse() == 0,
              "T15.2 capture unit records preset/ptz/dwell/snapshot/clarity/ecc stages");
        cap.stop();
    }
    {
        // 15.3 ReportUnit：encodeBatch / 原图拷贝 / 平台报告组装发布 / 上传入队 分开计时。
        FrameBlockPool pool(4, 256);
        FrameHandle fh;
        const bool acq = pool.acquire(fh);
        const std::uint8_t jpeg[] = {0xFF, 0xD8, 0xFF, 0xD9};
        if (acq) {
            std::memcpy(pool.map(fh), jpeg, sizeof(jpeg));
            FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(jpeg);
            fm.width = 2; fm.height = 2; fm.tsMs = 1764490980000LL;
            pool.setMeta(fh, fm);
        }
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        MessageBus bus;
        RecordingUploader up;
        CountingBatchEncoder enc;
        ReportPipeline rp;
        rp.init(rt, &bus, &up, &enc);

        ReportRequest req;
        req.meta.taskName = "t15-report"; req.meta.sipId = "sip"; req.meta.channel = "ch1";
        req.meta.localChannel = 1; req.meta.presetSn = 2; req.meta.totalPoints = 3;
        req.meta.alarmUpload = "http://platform.test/report";
        req.meta.silentUploadUrl = "http://silent.test/upload";
        req.frame = FrameLease(&pool, fh);
        ReportPointVerdict p1;
        p1.busId = 2; p1.name = "p2"; p1.calType = 2;
        p1.verdict.hasBox = true; p1.verdict.bx1 = 1; p1.verdict.by1 = 2;
        p1.verdict.bx2 = 3; p1.verdict.by2 = 4;
        p1.verdict.alarmDesc = "hit"; p1.verdict.alarmType = "SwitchValue";
        p1.toPlatform = true; p1.platformSeq = 1;
        req.points.push_back(std::move(p1));
        ReportPointVerdict p2;
        p2.busId = 3; p2.name = "p3"; p2.calType = 2;
        p2.verdict.alarmType = "SwitchValue"; p2.toPlatform = true; p2.platformSeq = 2;
        req.points.push_back(std::move(p2));
        ReportPointVerdict p3;
        p3.busId = 4; p3.name = "p4"; p3.toOurs = true; p3.silentText = "maybe";
        p3.verdict.detected = true; p3.verdict.confidence = 0.4f;
        req.points.push_back(std::move(p3));

        const bool accepted = rp.reportUnit.submit(std::move(req));
        const bool idle = rp.waitIdle(3000);
        const UnitMetrics rm = rp.reportUnit.metrics();
        const StageMetrics* sEnc = findStage(rm, "encode");
        const StageMetrics* sCopy = findStage(rm, "copy-jpeg");
        const StageMetrics* sReport = findStage(rm, "report");
        const StageMetrics* sUpload = findStage(rm, "upload");
        check(acq && accepted && idle && rm.completed == 1 &&
              sEnc && sCopy && sReport && sUpload &&
              sEnc->count == 1 && sCopy->count == 1 &&
              sReport->count == 2 && sUpload->count == 1 &&
              pool.inUse() == 0,
              "T15.3 ReportUnit records encode/copy-jpeg/report/upload stages");
        rp.stop();
    }
    {
        // 15.4 Orchestrator：逐点 judge 与向 ReportUnit 提交请求的耗时。
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        InspectionOrchestrator orch;
        orch.configure(ps.orchestrator);
        orch.init(rt);
        orch.setChannelMap("ch1", 1);
        ReportUnit ru;
        ru.configure(ps.orchestrator);
        ru.init(rt);
        orch.setReportUnit(&ru);
        YyCalibration c1;
        c1.type = 2; c1.presetSn = 2;
        c1.x1 = 0; c1.y1 = 0; c1.x2 = 100; c1.y2 = 100;
        orch.setCalibration(1, 10, c1);
        YyCaptureUnit cap;
        cap.configure(ps.stream);
        cap.init(rt);
        orch.attachInspectionUnits(&cap, nullptr);

        Json cmd = Json::object();
        cmd["message_id"] = Json("t15-orch");
        Json tasks = Json::array();
        Json t = Json::object();
        t["taskName"] = Json("task"); t["cameraSipId"] = Json("sip");
        t["cameraChannel"] = Json("ch1"); t["alarmUpload"] = Json("http://u");
        Json algos = Json::array(); algos.push_back(Json("all")); t["algos"] = algos;
        Json psArr = Json::array();
        Json p = Json::object(); p["presetId"] = Json(2); p["presetName"] = Json("p2");
        psArr.push_back(p); t["presets"] = psArr; tasks.push_back(t); cmd["tasks"] = tasks;
        CommandMsg cm; cm.topic = topics::kCmdInspection; cm.json = makeJson(std::move(cmd));
        OrchMessage om(std::move(cm));
        orch.handleNow(om);

        FrameBlockPool pool(2, 128);
        FrameHandle h;
        const bool gotFrame = pool.acquire(h);
        if (gotFrame) {
            const std::uint8_t j[] = {0xFF, 0xD8, 0xFF, 0xD9};
            std::memcpy(pool.map(h), j, sizeof(j));
            FrameMeta fm; fm.format = FrameFormat::JPEG; fm.bytesUsed = sizeof(j);
            fm.tsMs = 1764490980000LL; pool.setMeta(h, fm);
        }
        RecognizedEvent ev;
        ev.routeId = "t15-orch#ch1#task"; ev.channel = 1; ev.presetSn = 2;
        ev.status = InferenceStatus::Success;
        ev.frame = FrameLease(&pool, h);
        ev.recs.push_back(YyRecognition{"KaiGuanOFF", 0.9f, 20, 20, 60, 60});
        OrchMessage evMsg(std::move(ev));
        orch.handleNow(evMsg);
        const bool idle = ru.waitIdle(3000);
        const UnitMetrics om2 = orch.metrics();
        const StageMetrics* sJudge = findStage(om2, "judge");
        const StageMetrics* sSubmit = findStage(om2, "submit");
        check(gotFrame && idle && sJudge && sSubmit &&
              sJudge->count == 1 && sSubmit->count == 1 &&
              sJudge->totalUs > 0 && sSubmit->totalUs > 0 &&
              ru.reportsGenerated() == 1 && pool.inUse() == 0,
              "T15.4 Orchestrator records judge/submit stages and hands report to ReportUnit");
        orch.requestStop();
        cap.stop();
        orch.stop();
        ru.stop();
    }
    {
        // 15.5 YyInferUnit 把 Inspector 的内部阶段并入 [infer] 快照。
        FrameBlockPool pool(2, 128);
        FrameHandle h;
        const bool gotFrame = pool.acquire(h);
        RuntimeManager rt;
        DefaultProfileProvider prof;
        const ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
        rt.init(ps);
        StageReportingInspector insp;
        YyInferUnit inf;
        inf.configure(ps.detect);
        inf.init(rt);
        inf.attach(&pool, &insp, nullptr);
        check(inf.start() > 0, "T15.5a infer unit starts for stage metrics");
        InferRequest ir;
        ir.routeId = "t15-infer"; ir.channel = 1; ir.presetSn = 2;
        ir.frame = FrameLease(&pool, h);
        const bool posted = (inf.post(std::move(ir)) == 0);
        const bool done = waitUntil([&] { return inf.metrics().processed >= 1; }, 3000);
        const UnitMetrics im = inf.metrics();
        const StageMetrics* sDecode = findStage(im, "decode");
        const StageMetrics* sMeter = findStage(im, "meter");
        check(gotFrame && posted && done && im.completed == 1 &&
              im.totalProcessUs > 0 &&
              sDecode && sDecode->count == 1 && sDecode->totalUs == 100 &&
              sMeter && sMeter->count == 2 && sMeter->totalUs == 500 &&
              sMeter->maxUs == 300 && pool.inUse() == 0,
              "T15.5 YyInferUnit merges inspector stage metrics into [infer]");
        inf.stop();
    }

    // ============ T16. 第三步观测：进程内 CPU/NPU 硬件指标 ============
    std::printf("-- T16 Hardware metrics (CPU/NPU) --\n");
    {
        std::uint64_t ticks = 0;
        const bool ok1 = parseProcStatCpuTicks(
            "1234 (iotbox (test) worker) S 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15", ticks);
        std::uint64_t badTicks = 0;
        const bool bad1 = parseProcStatCpuTicks("1234 (no fields)", badTicks);
        check(ok1 && ticks == 23 && !bad1,
              "T16.0 parse /proc/self/stat utime+stime with comm containing spaces/parens");
    }
    {
        double v = 0.0;
        const bool a = parseNpuLoadText("NPU load:  Core0: 0%, Core1: 12%, Core2: 24%,\n", v) &&
                       std::fabs(v - 12.0) < 0.01;
        const bool b = parseNpuLoadText("12@1000000000Hz\n", v) && std::fabs(v - 12.0) < 0.01;
        const bool c = parseNpuLoadText("45\n", v) && std::fabs(v - 45.0) < 0.01;
        const bool d = !parseNpuLoadText("not a load value", v);
        const bool e = !parseNpuLoadText("1000000000Hz", v);
        check(a && b && c && d && e,
              "T16.1 parse NPU load text (core percents / devfreq value / invalid)");
    }
    {
        HardwareMetrics m;
        m.cpuAvailable = true; m.processCpuPercent = 42.3;
        m.sampleWindowSec = 30.0; m.processCpuTimeMs = 123450;
        m.threads.push_back(CpuThreadMetrics{1234, "worker", 35.1});
        m.npuAvailable = true; m.npuLoadPercent = 23.0; m.npuSource = "/x/load";
        const std::string text = formatHardwareMetrics(m);
        HardwareMetrics u;
        u.cpuAvailable = false; u.cpuError = "no proc";
        u.npuAvailable = false; u.npuError = "no npu file";
        const std::string utext = formatHardwareMetrics(u);
        check(contains(text, "HARBOR HARDWARE METRICS") && contains(text, "[Hardware]") &&
              contains(text, "CPU Usage:   42.30%") && contains(text, "100%=1 core") &&
              contains(text, "window 30.00s") && contains(text, "total 123.45s") &&
              contains(text, "tid 1234") && contains(text, "worker") && contains(text, "35.10%") &&
              contains(text, "NPU Usage:   23.00%") && contains(text, "source=/x/load") &&
              contains(utext, "CPU Usage:   unavailable (no proc)") &&
              contains(utext, "NPU Usage:   unavailable (no npu file)"),
              "T16.2 format hardware metrics (CPU/threads/NPU + unavailable reasons)");
    }
    {
        const auto path = std::filesystem::temp_directory_path() /
            ("iotbox_npu_load_" +
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".txt");
        { std::ofstream f(path); f << "NPU load: Core0: 10%, Core1: 30%\n"; }
        HardwareSampler hs({path.string()}, 2);
        const HardwareMetrics m = hs.sample();
        const std::string text = formatHardwareMetrics(m);
        const bool readOk = m.npuAvailable && std::fabs(m.npuLoadPercent - 20.0) < 0.01 &&
                            m.npuSource == path.string() &&
                            contains(text, "NPU Usage:   20.00%") &&
                            contains(text, "source=" + path.string());
        std::error_code ec;
        std::filesystem::remove(path, ec);
        const std::string missing = path.string() + ".missing";
        HardwareSampler hs2({missing}, 2);
        const HardwareMetrics m2 = hs2.sample();
        check(readOk && !m2.npuAvailable && m2.npuError.find(missing) != std::string::npos &&
              contains(formatHardwareMetrics(m2), "NPU Usage:   unavailable"),
              "T16.3 HardwareSampler reads NPU load file and reports missing path");
    }
    {
        HardwareSampler hs;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        const HardwareMetrics m = hs.sample();
        const std::string text = formatHardwareMetrics(m);
        check(m.cpuAvailable && std::isfinite(m.processCpuPercent) &&
              m.processCpuPercent >= 0.0 && m.sampleWindowSec > 0.0 &&
              contains(text, "HARBOR HARDWARE METRICS") && contains(text, "CPU Usage:"),
              "T16.4 HardwareSampler samples process CPU and formats output");
    }

    std::printf("\n======== Result: %d passed, %d failed ========\n", gPass, gFail);
    return gFail ? 1 : 0;
}
