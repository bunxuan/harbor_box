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
#include "iotbox/vision/ecc_offset.h"
#include "iotbox/vision/clarity.h"
#include "iotbox/vision/report_image.h"
#include "iotbox/core/json.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/yongyao_codec.h"
#include "iotbox/business/inspection/rknn_inspector.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace iotbox;
using namespace std::chrono_literals;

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
    if (argc < 3) {
        std::fprintf(stderr,
                     "usage: %s <config.json> <task.json> [--dry-run]\n",
                     argv[0]);
        return 2;
    }
    const std::string configPath = argv[1];
    const std::string taskPath = argv[2];
    bool dryRun = false;
    for (int i = 3; i < argc; ++i) {
        if (std::string(argv[i]) == "--dry-run") dryRun = true;
        else {
            std::fprintf(stderr, "[inspect] unknown arg: %s\n", argv[i]);
            return 2;
        }
    }

    // —— 1) 统一配置装载（config.json 是唯一入口） ——
    AppConfig cfg;
    std::string err;
    if (!loadAppConfig(configPath, cfg, err)) {
        std::fprintf(stderr, "[inspect] config load failed: %s\n", err.c_str());
        return 1;
    }
    if (cfg.synthetic) {
        std::fprintf(stderr,
                     "[inspect] nvr_synthetic=true 是旧合成链路，不能喂 RKNN；"
                     "请用真实 NVR 或 iotbox_replay\n");
        return 3;
    }

    std::printf("[inspect] config=%s platform=%s\n", cfg.configPath.c_str(), cfg.platform.c_str());
    std::printf("[inspect] nvr=%s capture=%dx%d dwell=%dms retries=%d clarity=%.1f\n",
                cfg.nvrIp.c_str(), cfg.captureWidth, cfg.captureHeight,
                cfg.dwellMs, cfg.maxRetries, static_cast<double>(cfg.clarityThreshold));
    std::printf("[inspect] calibration=%zu points, camera map=%zu, standard=%s\n",
                cfg.calibrations.size(), cfg.cameraChannels.size(), cfg.standardRoot.c_str());
    std::printf("[inspect] mqtt topic=%s, model platform=%s\n",
                cfg.mqttTopic.c_str(), cfg.platform.c_str());

    if (cfg.nvrIp.empty()) {
        std::fprintf(stderr, "[inspect] nvr_ip empty; set it in config.json\n");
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
        std::fprintf(stderr, "[inspect] RKNN load failed: %s\n", err.c_str());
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

    // —— 7) 任务解码（永耀原始 payload，不是手写 Route） ——
    const std::string taskText = readText(taskPath, err);
    if (taskText.empty()) {
        std::fprintf(stderr, "[inspect] task load failed: %s\n", err.c_str());
        return 5;
    }
    ByteBuffer raw;
    raw.data.assign(taskText.begin(), taskText.end());
    Message cmd;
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
            std::fprintf(stderr, "[inspect] task decode failed: %s\n", taskPath.c_str());
            return 5;
        }
    }

    int expected = 0;
    if (cmd.payload.json) {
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
    }
    if (expected <= 0) {
        std::fprintf(stderr, "[inspect] task has no presets\n");
        return 5;
    }

    for (auto& c : caps) c->start();
    inf.start();
    orch.start();
    layer.start();
    bus.publish(cmd);

    const int waitMs = std::min(290000, expected * (hik.dwellMs + 5000) + 10000);
    std::printf("[inspect] task=%s presets=%d wait<=%dms...\n",
                taskPath.c_str(), expected, waitMs);
    for (int i = 0; i < waitMs / 100; ++i) {
        if (orch.phase() == InspPhase::DONE) break;
        std::this_thread::sleep_for(100ms);
    }
    if (orch.phase() != InspPhase::DONE) {
        std::printf("[inspect] wait timeout, phase=%d\n", static_cast<int>(orch.phase()));
    }

    std::printf("[inspect] phase=%d processed=%zu reports=%zu aborted=%zu\n",
                static_cast<int>(orch.phase()), orch.processedCount(),
                orch.reportCount(), orch.abortedCount());
    if (dryRun) {
        std::printf("[inspect] dry-run HTTP post count=%zu last_url=%s\n",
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
