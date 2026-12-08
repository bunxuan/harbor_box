// inspect_main.cpp — 生产巡检入口：统一读 JSON 配置 -> NVR/RKNN/编排/上报
//
// 用法:
//   iotbox_inspect <config.json> <task.json> [--dry-run]
//
// config.json 是唯一入口，同目录默认装载 camera.json / model.json /
// calibration.json / standard/；路径可在 config.json 里覆盖。
// task.json 是永耀下发的 /polling_task_config 原始 JSON，交给 YongYaoCodec 归一。
//
// --dry-run   报告用 RecordingHttpClient，不真的 POST（本地验证用）。
// 生产推理走真实 NVR 抓图；NvrDevice 的合成帧不是 JPEG/BGR，不能喂 RKNN。
#include "iotbox/config/app_config.h"
#include "iotbox/core/logx.h"
#include "iotbox/vision/ecc_offset.h"
#include "iotbox/vision/clarity.h"
#include "iotbox/vision/report_image.h"
#include "iotbox/core/json.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/yongyao_codec.h"
#include "iotbox/business/inspection/rknn_inspector.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace iotbox;
using namespace std::chrono_literals;

static std::atomic<bool> gStop{false};
extern "C" void iotboxInspectSignal(int) { gStop.store(true); }

namespace {

std::string readText(const std::string& path, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        err = "cannot open " + path;
        return {};
    }
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

PlatformId parsePlatform(const std::string& p) {
    if (p == "rk3568") return PlatformId::RK3568;
    if (p == "rk3576") return PlatformId::RK3576;
    if (p == "rk3588") return PlatformId::RK3588;
    return PlatformId::GENERIC;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        logx::warn("",
                     "usage: %s <config.json> [<task.json>] [--mqtt] [--dry-run]\n"
                     "  <task.json>  先跑一单(永耀原始 payload)\n"
                     "  --mqtt       常驻: 连 config 里的 mqtt_ip, 订阅 mqtt_topic, 等平台下发\n"
                     "  --dry-run    报告用 RecordingHttpClient, 不真 POST\n",
                     argv[0]);
        return 2;
    }
    const std::string configPath = argv[1];
    std::string taskPath;
    bool dryRun = false;
    bool mqttMode = false;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--dry-run") dryRun = true;
        else if (a == "--mqtt") mqttMode = true;
        else if (!a.empty() && a[0] != '-') taskPath = a;
        else {
            logx::warn("", "[inspect] unknown arg: %s\n", a.c_str());
            return 2;
        }
    }
    if (taskPath.empty() && !mqttMode) {
        logx::warn("", "[inspect] need <task.json> or --mqtt\n");
        return 2;
    }
    std::signal(SIGINT, iotboxInspectSignal);
    std::signal(SIGTERM, iotboxInspectSignal);

    // —— 1) 统一配置装载（config.json 是唯一入口） ——
    AppConfig cfg;
    std::string err;
    if (!loadAppConfig(configPath, cfg, err)) {
        logx::warn("", "[inspect] config load failed: %s\n", err.c_str());
        return 1;
    }
    if (cfg.synthetic) {
        logx::warn("",
                     "[inspect] nvr_synthetic=true 是旧合成链路，不能喂 RKNN；"
                     "请用真实 NVR 或 iotbox_replay\n");
        return 3;
    }

    // 日志落盘: 控制台照旧, 同时追加到文件(自动滚动); 失败不致命, 只提示一句
    if (!cfg.logFile.empty()) {
        if (!logx::setFile(cfg.logFile.c_str(), cfg.logMaxBytes, cfg.logBackups))
            logx::warn("", "[inspect] log file open failed: %s\n", cfg.logFile.c_str());
    }

    logx::info("", "[inspect] config=%s platform=%s\n", cfg.configPath.c_str(), cfg.platform.c_str());
    logx::info("", "[inspect] nvr=%s capture=%dx%d dwell=%dms retries=%d clarity=%.1f\n",
                cfg.nvrIp.c_str(), cfg.captureWidth, cfg.captureHeight,
                cfg.dwellMs, cfg.maxRetries, static_cast<double>(cfg.clarityThreshold));
    logx::info("", "[inspect] calibration=%zu points, camera map=%zu, standard=%s\n",
                cfg.calibrations.size(), cfg.cameraChannels.size(), cfg.standardRoot.c_str());
    logx::info("", "[inspect] mqtt topic=%s, model platform=%s\n",
                cfg.mqttTopic.c_str(), cfg.platform.c_str());

    if (cfg.nvrIp.empty()) {
        logx::warn("", "[inspect] nvr_ip empty; set it in config.json\n");
        return 3;
    }

    // —— 2) 设备：生产 NVR ——
    CurlCliNvrHttpClient nvrHttp(cfg.nvrUsername, cfg.nvrPassword, 10);
    auto dev = std::make_unique<NvrDevice>(
        static_cast<std::uint32_t>(cfg.poolSlots), cfg.frameBytes);
    NvrDevice* cam = dev.get();
    cam->setHttpClient(&nvrHttp);
    cam->configureNvr(cfg.nvrIp, cfg.nvrUsername, cfg.nvrPassword, 1,
                      cfg.captureWidth, cfg.captureHeight);
    DeviceConfig dc;
    dc.id = 7001;
    dc.name = "production-nvr";
    dc.type = DeviceType::NVR;
    cam->open(dc);

    DeviceManager devices;
    devices.registerDevice(std::move(dev));
    DeviceControlService control;
    control.attach(&devices);

    // —— 3) 运行时与编排器 ——
    RuntimeManager rt;
    DefaultProfileProvider prof;
    ResourceProfileSet ps = prof.forPlatform(parsePlatform(cfg.platform));
    ps.detect.thread.initThreads = 1;      // RKNN context 单线程，避免多线程共享问题
    rt.init(ps);

    MessageBus bus;
    InspectionOrchestrator orch;
    orch.configure(ps.orchestrator);
    orch.init(rt);
    orch.attach(rt, &devices, &bus, &control);
    orch.setReportToken(cfg.token);
    orch.setStandardRoot(cfg.standardRoot);
    for (const auto& kv : cfg.cameraChannels) orch.setChannelMap(kv.first, kv.second);
    for (const auto& c : cfg.calibrations) {
        orch.setCalibration(c.localChannel, c.cal.busId, c.cal);
    }

    // —— 4) 真 RKNN 推理 ——
    RknnInspector inspector;
    RknnInspectorConfig ic;
    ic.meterModel       = cfg.meterModel;
    ic.pointerModel     = cfg.pointerModel;
    ic.boxOpenModel     = cfg.boxOpenModel;
    ic.brokenGlassModel = cfg.brokenGlassModel;
    ic.meterInput       = cfg.meterInput;
    ic.boxInput         = cfg.boxInput;
    ic.objThreshold     = cfg.objThreshold;
    ic.nmsThreshold     = cfg.nmsThreshold;
    if (!inspector.load(ic, err)) {
        logx::warn("", "[inspect] RKNN load failed: %s\n", err.c_str());
        return 4;
    }

    // —— 5) 每个本地通道一个采图单元；共享一个 NVR/帧池 ——
    const int maxLocal = [&]() {
        int m = 1;
        for (const auto& kv : cfg.cameraChannels) m = std::max(m, kv.second);
        for (const auto& c : cfg.calibrations) m = std::max(m, c.localChannel);
        return m;
    }();
    HikConfig hik;
    hik.nvrIp = cfg.nvrIp;
    hik.username = cfg.nvrUsername;
    hik.password = cfg.nvrPassword;
    hik.captureWidth = cfg.captureWidth;
    hik.captureHeight = cfg.captureHeight;
    hik.dwellMs = cfg.dwellMs;
    hik.maxRetries = cfg.maxRetries;
    hik.clarityThreshold = cfg.clarityThreshold;

    EccOffsetEstimator offsetEstimator;
    ClarityEstimator   clarityEstimator;    // 清晰度: 真机设备侧没有, 按 Python get_img_clarity 补算
    ReportImageEncoder imageEncoder;        // 报告配图: 整帧标注图 -> JPEG q85 -> base64
    orch.setImageEncoder(&imageEncoder);
    std::vector<std::unique_ptr<YyCaptureUnit>> caps;
    std::vector<YyCaptureUnit*> capPtrs;
    for (int ch = 1; ch <= maxLocal; ++ch) {
        auto c = std::make_unique<YyCaptureUnit>();
        c->configure(ps.stream);
        c->init(rt);
        c->attach(&devices, &control, dc.id, &cam->pool(), hik, &orch,
                  &offsetEstimator, &clarityEstimator);
        capPtrs.push_back(c.get());
        caps.push_back(std::move(c));
    }

    YyInferUnit inf;
    inf.configure(ps.detect);
    inf.init(rt);
    inf.attach(&cam->pool(), &inspector, &orch);
    orch.attachInspectionUnits(capPtrs, &inf);

    // —— 6) L1/IPC：任务 JSON 走 YongYaoCodec；报告走 HTTP egress ——
    AuthService auth;
    auth.allowConnection(99);               // 永耀平台长连接不带 JWT
    PresentationLayer layer;
    layer.init(cfg.configJson, &bus, &auth);
    layer.setReportToken(cfg.token);
    layer.trustInbound(ProtocolId::MQTT, cfg.mqttTopic);
    layer.codecs().add(std::make_shared<YongYaoCodec>());

    CurlCliHttpClient curlHttp(10);
    RecordingHttpClient recordingHttp;
    IHttpClient* http = dryRun ? static_cast<IHttpClient*>(&recordingHttp) : &curlHttp;
    layer.setHttpClient(http);

    std::size_t reports = 0;
    bus.subscribe("cmd/inspection", orch.inputQueue());
    bus.subscribe("cmd/inspection-stop", [&orch](const Message&) { orch.requestStop(); });
    bus.subscribe("evt/inspection-report", [&](const Message& m) {
        ++reports;
        layer.enqueueEgress(m);
    });

    // —— 7) 任务解码（--task 模式先跑一单；--mqtt 模式等 broker 下发） ——
    int expected = 0;
    Message cmd;
    if (!taskPath.empty()) {
        const std::string taskText = readText(taskPath, err);
        if (taskText.empty()) {
            logx::warn("", "[inspect] task load failed: %s\n", err.c_str());
            return 5;
        }
        ByteBuffer raw;
        raw.data.assign(taskText.begin(), taskText.end());
        JsonPtr direct = Json::parse(taskText);
        if (direct && direct->isObject() && direct->has("tasks")) {
            // 也接受已经归一好的 cmd/inspection JSON，现场排障时不用再包一层 event。
            cmd.type = MsgType::COMMAND;
            cmd.payload.topic = "cmd/inspection";
            cmd.payload.json = direct;
        } else {
            YongYaoCodec codec;
            codec.feed(raw);
            if (!codec.decode(cmd)) {
                logx::warn("", "[inspect] task decode failed: %s\n", taskPath.c_str());
                return 5;
            }
        }
        Json& tasks = (*cmd.payload.json)["tasks"];
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            // 任务里没带 alarm_upload 时回落到 config.json 的 notify_url
            if (tasks[i]["alarmUpload"].asString("").empty() && !cfg.notifyUrl.empty()) {
                tasks[i]["alarmUpload"] = Json(cfg.notifyUrl);
            }
        }
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            expected += static_cast<int>(tasks[i]["presets"].size());
        }
        if (expected <= 0) {
            logx::warn("", "[inspect] task has no presets\n");
            return 5;
        }
    }

    for (auto& c : caps) c->start();
    inf.start();
    orch.start();
    layer.start();
    if (cmd.payload.json) bus.publish(cmd);

    if (mqttMode) {
        // 常驻: MQTT 收包 -> L1 解码 -> bus -> Orchestrator, 每次任务异步跑, 不占网络线程。
        logx::info("", "[inspect] mqtt mode: topic=%s, waiting for task (Ctrl-C to quit)\n",
                    cfg.mqttTopic.c_str());
        if (cmd.payload.json) logx::info("", "[inspect] preloaded task=%s published\n", taskPath.c_str());
        while (!gStop.load()) std::this_thread::sleep_for(200ms);
    } else {
        const int waitMs = std::min(290000, expected * (hik.dwellMs + 5000) + 10000);
        logx::info("", "[inspect] task=%s presets=%d wait<=%dms...\n",
                    taskPath.c_str(), expected, waitMs);
        for (int i = 0; i < waitMs / 100; ++i) {
            if (orch.phase() == InspPhase::DONE) break;
            std::this_thread::sleep_for(100ms);
        }
        if (orch.phase() != InspPhase::DONE) {
            logx::info("", "[inspect] wait timeout, phase=%d\n", static_cast<int>(orch.phase()));
        }
    }

    logx::info("", "[inspect] phase=%d processed=%zu reports=%zu aborted=%zu\n",
                static_cast<int>(orch.phase()), orch.processedCount(),
                orch.reportCount(), orch.abortedCount());
    if (dryRun) {
        logx::info("", "[inspect] dry-run HTTP post count=%zu last_url=%s\n",
                    recordingHttp.postCount(),
                    recordingHttp.lastUrl.empty() ? "-" : recordingHttp.lastUrl.c_str());
    }

    layer.stop();
    orch.stop();
    for (auto& c : caps) c->stop();
    inf.stop();
    devices.stopAll();
    return orch.reportCount() > 0 ? 0 : 6;
}
