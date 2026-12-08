// lab_main.cpp — 实验室单通道真机入口
//
// 用法(在 harbor_box 根目录，或传全路径):
//   iotbox_lab <config.json> <task.json> [--synthetic] [--rknn] [--channel N]
//
// 与 iotbox_inspect 共用同一套 AppConfig：config.json 是唯一入口，同目录装载
// camera.json / model.json / calibration.json / standard/。区别只有三点：
//   1) 只起一个 NVR 设备 + 一个采图单元，只跑 --channel 指定的本地通道(默认取
//      camera.json 里最小的本地通道，再没有就 1)，用于现场单点排障；
//   2) 报告只打印到 stdout，不 POST；
//   3) 默认 MockInspector(Windows 无 RKNN)，板端加 --rknn 切真实 RknnInspector。
//
// --synthetic  不接 NVR，用 NvrDevice 合成帧跑链路(只能配 Mock，合成帧不是 JPEG/BGR)
// --rknn       真实 RKNN 推理；未用 OpenCV+RKNN 构建时直接报错退出，不静默退回 Mock
// --channel N  指定本地通道号
#include "iotbox/config/app_config.h"
#include "iotbox/core/json.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/yongyao_codec.h"
#include "iotbox/vision/ecc_offset.h"
#ifdef IOTBOX_LAB_WITH_RKNN
#include "iotbox/business/inspection/rknn_inspector.h"
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace iotbox;

namespace {

std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        std::fprintf(stderr, "[lab] cannot open %s\n", path.c_str());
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

// 仅 Mock 用：把标定类型映射成判定器认识的类别名
const char* mockClassOf(int type) {
    switch (type) {
        case 1: return "YiBiao";
        case 2: return "YaBanON";
        case 3: return "DengON";
        case 4: return "box_open";
        case 5: return "broken";
        default: return "DengON";
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr,
                     "usage: %s <config.json> <task.json> "
                     "[--synthetic] [--rknn] [--channel N]\n",
                     argv[0]);
        return 2;
    }
    const std::string configPath = argv[1];
    const std::string taskPath   = argv[2];
    bool synthetic = false;
    bool wantRknn  = false;
    int  forcedChannel = 0;
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--synthetic") {
            synthetic = true;
        } else if (a == "--rknn") {
            wantRknn = true;
        } else if (a == "--channel" && i + 1 < argc) {
            forcedChannel = std::atoi(argv[++i]);
        } else {
            std::fprintf(stderr, "[lab] unknown arg: %s\n", a.c_str());
            return 2;
        }
    }

    // —— 1) 统一配置装载（与 iotbox_inspect 同一套） ——
    AppConfig cfg;
    std::string err;
    if (!loadAppConfig(configPath, cfg, err)) {
        std::fprintf(stderr, "[lab] config load failed: %s\n", err.c_str());
        return 1;
    }
    if (synthetic) cfg.synthetic = true;
    if (cfg.synthetic && wantRknn) {
        std::fprintf(stderr,
                     "[lab] --synthetic 和 --rknn 不能同时用：合成帧不是 JPEG/BGR，喂不了 RKNN\n");
        return 2;
    }
    if (!cfg.synthetic && (cfg.nvrPassword.empty() || cfg.nvrPassword == "CHANGE_ME")) {
        std::fprintf(stderr, "[lab] set nvr_password in %s first (or pass --synthetic)\n",
                     configPath.c_str());
        return 2;
    }

    // 本地通道：显式 --channel 优先，否则取 camera.json 最小映射，再否则 1
    int channel = forcedChannel;
    if (channel <= 0) {
        for (const auto& kv : cfg.cameraChannels) {
            channel = (channel == 0) ? kv.second : std::min(channel, kv.second);
        }
        if (channel <= 0) channel = 1;
    }
    std::printf("[lab] config=%s channel=%d mode=%s\n",
                configPath.c_str(), channel,
                cfg.synthetic ? "synthetic" : "nvr");

    // —— 2) 设备：单通道 NVR ——
    CurlCliNvrHttpClient nvrHttp(cfg.nvrUsername, cfg.nvrPassword, 10);
    auto dev = std::make_unique<NvrDevice>(
        static_cast<std::uint32_t>(cfg.poolSlots), cfg.frameBytes);
    NvrDevice* cam = dev.get();
    if (!cfg.synthetic) {
        cam->setHttpClient(&nvrHttp);
        cam->configureNvr(cfg.nvrIp, cfg.nvrUsername, cfg.nvrPassword, channel,
                          cfg.captureWidth, cfg.captureHeight);
    }
    DeviceConfig dc;
    dc.id   = 7001;
    dc.name = "lab-nvr";
    cam->open(dc);

    DeviceManager devices;
    devices.registerDevice(std::move(dev));
    DeviceControlService control;
    control.attach(&devices);

    // —— 3) 运行时 + 编排器 ——
    RuntimeManager rt;
    DefaultProfileProvider prof;
    ResourceProfileSet ps = prof.forPlatform(parsePlatform(cfg.platform));
    if (wantRknn) ps.detect.thread.initThreads = 1;   // RKNN context 单线程
    rt.init(ps);

    MessageBus bus;
    InspectionOrchestrator orch;
    orch.configure(ps.orchestrator);
    orch.init(rt);
    orch.attach(rt, &devices, &bus, &control);
    orch.setReportToken(cfg.token.empty() ? "lab" : cfg.token);
    orch.setStandardRoot(cfg.standardRoot);          // ECC 标准图根目录
    for (const auto& kv : cfg.cameraChannels) orch.setChannelMap(kv.first, kv.second);

    // 标定：只接本通道的点，别的通道由编排者按“无采图单元”跳过
    std::size_t used = 0, otherChannel = 0;
    for (const auto& c : cfg.calibrations) {
        if (c.localChannel != channel) { ++otherChannel; continue; }
        orch.setCalibration(channel, c.cal.busId, c.cal);
        ++used;
    }
    std::printf("[lab] calibration: %zu point(s) on channel %d, %zu on other channels skipped\n",
                used, channel, otherChannel);
    if (used == 0) {
        std::fprintf(stderr, "[lab] no calibration point for channel %d\n", channel);
        return 3;
    }

    // —— 4) 推理：默认 Mock，--rknn 走真机 ——
    MockInspector mockInspector;
    std::unordered_map<int, std::vector<YyRecognition>> scenes;
    IInspector* inspector = nullptr;
#ifdef IOTBOX_LAB_WITH_RKNN
    RknnInspector rknnInspector;
#endif

    if (wantRknn) {
#ifdef IOTBOX_LAB_WITH_RKNN
        RknnInspectorConfig ic;
        ic.meterModel       = cfg.meterModel;
        ic.pointerModel     = cfg.pointerModel;
        ic.boxOpenModel     = cfg.boxOpenModel;
        ic.brokenGlassModel = cfg.brokenGlassModel;
        ic.meterInput       = cfg.meterInput;
        ic.boxInput         = cfg.boxInput;
        ic.objThreshold     = cfg.objThreshold;
        ic.nmsThreshold     = cfg.nmsThreshold;
        if (!rknnInspector.load(ic, err)) {
            std::fprintf(stderr, "[lab] RKNN load failed: %s\n", err.c_str());
            return 6;
        }
        inspector = &rknnInspector;
        std::printf("[lab] inspector=RKNN meter=%s pointer=%s\n",
                    cfg.meterModel.c_str(), cfg.pointerModel.c_str());
#else
        std::fprintf(stderr,
                     "[lab] --rknn 需要 OpenCV+RKNN 构建（iotbox_rknn）；"
                     "当前是纯标准库构建，不能静默退回 Mock\n");
        return 6;
#endif
    } else {
        for (const auto& c : cfg.calibrations) {
            if (c.localChannel != channel) continue;
            YyRecognition r;
            r.cls   = mockClassOf(c.cal.type);
            r.score = 0.95f;
            r.x1 = c.cal.x1; r.y1 = c.cal.y1;
            r.x2 = c.cal.x2; r.y2 = c.cal.y2;
            r.angle = (c.cal.type == 1) ? 45.f : 0.f;
            scenes[c.cal.presetSn].push_back(r);
        }
        for (const auto& kv : scenes) mockInspector.setScene(kv.first, kv.second);
        inspector = &mockInspector;
        std::printf("[lab] inspector=MOCK（框=标定 ROI 原样，score=0.95，判定必命中；"
                    "只验链路，不验模型）\n");
    }

    // —— 5) 采图 + 推理单元（带 ECC 偏移） ——
#ifdef IOTBOX_LAB_WITH_ECC
    EccOffsetEstimator offsetEstimator;
    IOffsetEstimator* offset = &offsetEstimator;
    std::printf("[lab] offset=ECC standardRoot=%s\n", cfg.standardRoot.c_str());
#else
    IOffsetEstimator* offset = nullptr;
    std::printf("[lab] offset=DISABLED（本次构建无 OpenCV）：dx/dy 固定 0\n");
#endif

    HikConfig hik;
    hik.nvrIp            = cfg.nvrIp;
    hik.username         = cfg.nvrUsername;
    hik.password         = cfg.nvrPassword;
    hik.captureWidth     = cfg.captureWidth;
    hik.captureHeight    = cfg.captureHeight;
    hik.dwellMs          = cfg.synthetic ? 20 : cfg.dwellMs;
    hik.maxRetries       = cfg.maxRetries;
    hik.clarityThreshold = cfg.clarityThreshold;

    YyCaptureUnit cap;
    cap.configure(ps.stream);
    cap.init(rt);
    cap.attach(&devices, &control, dc.id, &cam->pool(), hik, &orch, offset);
    YyInferUnit inf;
    inf.configure(ps.detect);
    inf.init(rt);
    inf.attach(&cam->pool(), inspector, &orch);

    orch.attachInspectionUnits(&cap, &inf);
    bus.subscribe("cmd/inspection", orch.inputQueue());
    bus.subscribe("cmd/inspection-stop", [&orch](const Message&) { orch.requestStop(); });
    bus.subscribe("evt/inspection-report", [](const Message& m) {
        std::printf("[lab report] %s\n", m.payload.json ? m.payload.json->dump().c_str() : "{}");
    });

    cap.start();
    inf.start();
    orch.start();

    // —— 6) 任务：永耀原始 payload -> YongYaoCodec ——
    const std::string taskText = readFile(taskPath);
    if (taskText.empty()) {
        std::fprintf(stderr, "[lab] bad task: %s\n", taskPath.c_str());
        return 4;
    }
    ByteBuffer raw;
    raw.data.assign(taskText.begin(), taskText.end());
    YongYaoCodec codec;
    codec.feed(raw);
    Message cmd;
    if (!codec.decode(cmd)) {
        std::fprintf(stderr, "[lab] task decode failed\n");
        return 5;
    }

    int expected = 0;
    if (cmd.payload.json) {
        Json& tasks = (*cmd.payload.json)["tasks"];
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            expected += static_cast<int>(tasks[i]["presets"].size());
        }
    }
    const int waitMs = std::min(expected > 0 ? expected * (hik.dwellMs + 5000) + 10000 : 30000,
                                290000);
    bus.publish(cmd);

    std::printf("[lab] task sent: %s, %d point(s), wait up to %ds...\n",
                taskPath.c_str(), expected, waitMs / 1000);
    for (int i = 0; i < waitMs / 100; ++i) {
        if (orch.phase() == InspPhase::DONE) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (orch.phase() != InspPhase::DONE)
        std::printf("[lab] wait timeout, command may still be running\n");

    std::printf("[lab] phase=%d processed=%zu reports=%zu aborted=%zu\n",
                static_cast<int>(orch.phase()), orch.processedCount(),
                orch.reportCount(), orch.abortedCount());

    orch.stop();
    cap.stop();
    inf.stop();
    cam->close();
    return orch.reportCount() > 0 ? 0 : 7;
}
