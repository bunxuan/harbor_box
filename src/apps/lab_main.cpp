// lab_main.cpp — 实验室单通道真机入口
//
// 用法(在 harbor_box 根目录，或把 resources 路径传全):
//   iotbox_lab C:/JyB/pwo/inspection/lab/resources/config.json C:/JyB/pwo/inspection/lab/task_one.json
//
// 这条路径只做一件事: 让 NvrDevice 真正经过 ISAPI 去 192.168.31.99 的 D1 通道，
// 顺序是 goto -> 等 dwellMs -> picture -> 合成/推理 -> 打印报告。
// MQTT 不在这里起；任务 JSON 直接从文件喂给 YongYaoCodec，和线上 payload 同一形状。
#include "iotbox/iotbox.h"

#include <chrono>
#include <cstdio>
#include <fstream>
#include <iterator>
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

int jsonInt(const JsonPtr& j, const char* key, int def) {
    return j ? static_cast<int>((*j)[key].asInt(def)) : def;
}

std::string jsonStr(const JsonPtr& j, const char* key, const std::string& def = "") {
    return j ? (*j)[key].asString(def) : def;
}

std::string dirOf(const std::string& path) {
    const std::size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? std::string(".") : path.substr(0, p);
}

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
    const std::string cfgPath  = argc > 1 ? argv[1] : "resources/config.json";
    const std::string taskPath = argc > 2 ? argv[2] : "task_one.json";

    JsonPtr cfg = Json::parse(readFile(cfgPath));
    if (!cfg) {
        std::fprintf(stderr, "[lab] bad config: %s\n", cfgPath.c_str());
        return 1;
    }

    const std::string nvrIp   = jsonStr(cfg, "nvr_ip", "192.168.31.99");
    const std::string nvrUser = jsonStr(cfg, "nvr_username", "admin");
    const std::string nvrPass = jsonStr(cfg, "nvr_password", "");
    const bool synthetic = argc > 3 && std::string(argv[3]) == "--synthetic";
    if (!synthetic && (nvrPass.empty() || nvrPass == "CHANGE_ME_NVR_ADMIN_PASSWORD")) {
        std::fprintf(stderr, "[lab] set nvr_password in %s first (or pass --synthetic)\n", cfgPath.c_str());
        return 2;
    }
    const int capW = jsonInt(cfg, "nvr_capture_width", 960);
    const int capH = jsonInt(cfg, "nvr_capture_height", 540);
    const int dwellMs = synthetic ? 20 : jsonInt(cfg, "dwell_ms", 10000);

    // —— 设备: NVR 真机通道 1 / D1；HTTP 先走 curl CLI(Digest) ——
    CurlCliNvrHttpClient nvrHttp(nvrUser, nvrPass, 10);
    auto dev = std::make_unique<NvrDevice>(8, 512 * 1024);   // 960x540 JPEG 留足余量
    NvrDevice* cam = dev.get();
    if (!synthetic) {
        cam->setHttpClient(&nvrHttp);
        cam->configureNvr(nvrIp, nvrUser, nvrPass, 1, capW, capH);
    }

    DeviceConfig dc;
    dc.id   = 7001;
    dc.name = "lab-nvr-d1";
    cam->open(dc);

    DeviceManager devices;
    devices.registerDevice(std::move(dev));                  // 注意: registerDevice 返回 0
    DeviceControlService control;
    control.attach(&devices);

    RuntimeManager rt;
    DefaultProfileProvider prof;
    rt.init(prof.forPlatform(PlatformId::RK3588));
    MessageBus bus;

    InspectionOrchestrator orch;
    orch.configure(rt.profiles().orchestrator);
    orch.init(rt);
    orch.attach(rt, &devices, &bus, nullptr, nullptr, &control, nullptr);
    orch.setChannelMap("34020000001320000001", 1);
    orch.setReportToken("lab");

    // —— 标定/场景: 有 calibration.json 就按全部业务点建; 没有则退回单点 ——
    MockInspector mockIns;
    std::unordered_map<int, std::vector<YyRecognition>> scenes;
    const std::string calPath = dirOf(cfgPath) + "/calibration.json";
    JsonPtr cals = Json::parse(readFile(calPath));
    if (cals && cals->size() > 0) {
        for (std::size_t i = 0; i < cals->size(); ++i) {
            Json& cj = (*cals)[i];
            YyCalibration cal;
            cal.type = static_cast<int>(cj["type"].asInt(0));
            cal.x1 = static_cast<float>(cj["x1"].asNumber(0));
            cal.y1 = static_cast<float>(cj["y1"].asNumber(0));
            cal.x2 = static_cast<float>(cj["x2"].asNumber(0));
            cal.y2 = static_cast<float>(cj["y2"].asNumber(0));
            cal.range = static_cast<float>(cj["range"].asNumber(0));
            cal.replaceText = cj["replaceText"].asString("");
            cal.standardImg = cj["standardImg"].asString("");
            cal.presetSn = static_cast<int>(cj["presetSn"].asInt(0));
            cal.busId = static_cast<int>(cj["busId"].asInt(cal.presetSn));
            orch.setCalibration(1, cal.busId, cal);

            YyRecognition r;
            r.cls = mockClassOf(cal.type);
            r.score = 0.95f;
            r.x1 = cal.x1; r.y1 = cal.y1; r.x2 = cal.x2; r.y2 = cal.y2;
            r.angle = (cal.type == 1) ? 45.f : 0.f;
            scenes[cal.presetSn].push_back(r);
        }
        std::printf("[lab] loaded %zu calibration point(s) from %s\n",
                    cals->size(), calPath.c_str());
    } else {
        YyCalibration cal;
        cal.type = 3;
        cal.x1 = 100; cal.y1 = 100; cal.x2 = 150; cal.y2 = 150;
        cal.presetSn = 2;
        cal.busId = 2;
        orch.setCalibration(1, 2, cal);
        YyRecognition r;
        r.cls = "DengON";
        r.score = 0.95f;
        r.x1 = 100; r.y1 = 100; r.x2 = 150; r.y2 = 150;
        scenes[2].push_back(r);
        std::printf("[lab] no calibration.json, fallback single point p2\n");
    }
    for (auto& kv : scenes) mockIns.setScene(kv.first, kv.second);

    HikConfig hik;
    hik.captureWidth = capW;
    hik.captureHeight = capH;
    hik.dwellMs = dwellMs;
    hik.maxRetries = 3;
    hik.clarityThreshold = 120;

    YyCaptureUnit cap;
    cap.configure(rt.profiles().stream);
    cap.init(rt);
    cap.attach(&devices, &control, dc.id, &cam->pool(), hik, &orch);

    YyInferUnit inf;
    inf.configure(rt.profiles().detect);
    inf.init(rt);
    inf.attach(&cam->pool(), &mockIns, &orch);

    orch.attachInspectionUnits(&cap, &inf);
    bus.subscribe("cmd/inspection", orch.inputQueue());
    bus.subscribe("cmd/inspection-stop", [&orch](const Message&) { orch.requestStop(); });
    bus.subscribe("evt/inspection-report", [](const Message& m) {
        std::printf("[lab report] %s\n", m.payload.json ? m.payload.json->dump().c_str() : "{}");
    });

    cap.start();
    inf.start();
    orch.start();

    const std::string taskText = readFile(taskPath);
    if (taskText.empty()) {
        std::fprintf(stderr, "[lab] bad task: %s\n", taskPath.c_str());
        return 3;
    }
    ByteBuffer raw;
    raw.data.assign(taskText.begin(), taskText.end());
    YongYaoCodec codec;
    codec.feed(raw);
    Message cmd;
    if (!codec.decode(cmd)) {
        std::fprintf(stderr, "[lab] task decode failed\n");
        return 4;
    }

    int expected = 0;
    if (cmd.payload.json) {
        Json& tasks = (*cmd.payload.json)["tasks"];
        for (std::size_t i = 0; i < tasks.size(); ++i)
            expected += static_cast<int>(tasks[i]["presets"].size());
    }
    int waitMs = expected > 0 ? expected * (dwellMs + 5000) + 10000 : 30000;
    if (waitMs > 290000) waitMs = 290000;        // 单次工具调用上限内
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
    return orch.reportCount() > 0 ? 0 : 5;
}
