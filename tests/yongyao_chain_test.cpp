// yongyao_chain_test.cpp — 永耀链独立测试（M1 协议 / M2 判定 / M3 采图 / 执行单元 / 全链路）
//
// 断言式测试, 与 demo(main.cpp 演示段) 解耦。运行: build/yongyao_test
// 返回码: 0=全部通过, 1=存在失败(失败项逐条打印)。
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "iotbox/core/json.h"
#include "iotbox/core/topics.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/presentation.h"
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
static ByteBuffer toBytes(const std::string& s) {
    ByteBuffer b;
    b.data.assign(s.begin(), s.end());
    return b;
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

        const auto o1 = cap.capturePreset(1, 2);
        check(o1.ok && o1.meta.attempts == 1 && o1.meta.clarity == 200.f,
              "T5.1 normal preset passed in 1 attempt");
        check(raw->pool().refsOf(o1.frame) == 1, "T5.2 frame handle refs=1");
        raw->pool().release(o1.frame);
        check(raw->pool().refsOf(o1.frame) == 0, "T5.3 released, refcount zero, back to pool");
        {
            FrameMeta staleMeta;
            raw->pool().retain(o1.frame);
            check(raw->pool().refsOf(o1.frame) == 0 &&
                  raw->pool().map(o1.frame) == nullptr &&
                  !raw->pool().getMeta(o1.frame, staleMeta) &&
                  !raw->pool().setMeta(o1.frame, staleMeta),
                  "T5.3b zero-ref stale handle cannot retain/map/getMeta/setMeta");
        }
        const auto o2 = cap.capturePreset(1, 3);
        check(o2.ok && o2.meta.attempts == 2 && o2.meta.clarity == 200.f,
              "T5.4 blurry retry: 2nd attempt ok");
        raw->pool().release(o2.frame);
        // Python 口径: 第 3 次仍糊也照用(不丢点), 只在中间轮次重拍
        const auto o3 = cap.capturePreset(1, 4);
        check(o3.ok && o3.meta.attempts == 3 && o3.meta.clarity < 120.f,
              "T5.5 persistently blurry: 3rd attempt used anyway (python parity)");
        raw->pool().release(o3.frame);
        const auto o4 = cap.capturePreset(1, 5);
        check(o4.ok && o4.frame.epoch > o2.frame.epoch,
              "T5.6 slot reuse epoch increments (anti-ABA)");
        raw->pool().release(o4.frame);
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
        raw->pool().release(jh);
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
        InspectionOrchestrator orch;
        orch.configure(rt.profiles().orchestrator);
        orch.init(rt);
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
        orch.start();
        layer.start();

        // 第一轮: 完整巡检 5 预置位
        ByteBuffer cmdRaw = toBytes(makeCommand("t6-run", 0, 2, 6));
        layer.injectInbound(1, cmdRaw);
        std::this_thread::sleep_for(800ms);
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
        std::this_thread::sleep_for(500ms);
        check(orch.abortedCount() >= 1, "T6.2 stop command aborted remaining presets");
        check(orch.reportCount() > round1, "T6.3 presets done before stop still reported");

        // egress 全部发出: 永耀报告走 HTTP POST(alarm_upload), 不再占 MQTT 发送口
        std::this_thread::sleep_for(100ms);
        check(http.postCount() == orch.reportCount(), "T6.4 egress HTTP posts == reports (no loss)");
        check(http.lastUrl == "https://www.p-weishi.com:8403/bgd_interface/dataTrans/inspectionTour" &&
              http.lastToken == "test-token",
              "T6.5 egress target/token from command, not config default");
        orch.stop();
        infUnit.stop();
        capUnit.stop();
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
        orch.setImageUploader(&up);
        orch.setUploadDefaults("http://inspection.test/upload", "http://silent.test/upload");
        orch.setConfidenceThresholds(0.1f, 0.6f);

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
        orch.start();
        layer.start();

        ByteBuffer cmdRaw = toBytes(makeCommand("t8-run", 0, 2, 6));
        layer.injectInbound(1, cmdRaw);
        std::this_thread::sleep_for(800ms);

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
        std::this_thread::sleep_for(800ms);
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

        orch.stop();
        infUnit.stop();
        capUnit.stop();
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

    std::printf("\n======== Result: %d passed, %d failed ========\n", gPass, gFail);
    return gFail ? 1 : 0;
}
