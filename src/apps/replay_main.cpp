// replay_main.cpp — 用真实抓图目录模拟整条永耀巡检流程
//
// 用法:
//   iotbox_replay <imageDir> <calibration.json> <model.json> [camera.json] [standardDir]
//   或统一配置模式:
//   iotbox_replay --config <config.json> <imageDir>
//   默认每个物理预置位只取第一个业务点；IOTBOX_REPLAY_ALL=1 展开全部业务点。
//
// 例:
//   ./build/iotbox_replay
//     /home/ztl/harbor_box_lab/replay_images/captured_presets
//     /home/ztl/harbor_box_lab/replay_resources/calibration.json
//     /home/ztl/harbor_box_lab/replay_models.json
//     /home/ztl/harbor_box_lab/replay_resources/camera.json
//
// 不连 NVR/PTZ；用 ReplayNvrDevice 把 channel+preset 映射到 JPEG，
// 后面 YyCaptureUnit -> YyInferUnit -> InspectionJudge 原样复用。
#include "iotbox/core/json.h"
#include "iotbox/core/topics.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/presentation.h"
#include "iotbox/presentation/yongyao_codec.h"
#include "iotbox/config/app_config.h"
#include "iotbox/vision/ecc_offset.h"
#include "iotbox/vision/clarity.h"
#include "iotbox/vision/report_image.h"
#include "iotbox/business/inspection/rknn_inspector.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace iotbox;
namespace fs = std::filesystem;

namespace {

std::string readText(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

std::string jsonStr(const JsonPtr& j, const char* key, const std::string& def = "") {
    return j ? (*j)[key].asString(def) : def;
}

// 文件名: ch34020000001320000001_preset10_1777512413.jpg
bool parseImageName(const std::string& stem, std::string& channelSn, int& presetSn) {
    if (stem.rfind("ch", 0) != 0) return false;
    const std::size_t p = stem.find("_preset");
    if (p == std::string::npos) return false;
    channelSn = stem.substr(2, p - 2);
    const std::string tail = stem.substr(p + 7);
    const std::size_t us = tail.find('_');
    const std::string num = us == std::string::npos ? tail : tail.substr(0, us);
    try { presetSn = std::stoi(num); } catch (...) { return false; }
    return !channelSn.empty() && presetSn > 0;
}

struct PresetInfo {
    int busId = 0;
    std::string name;
    int type = 0;          // 标定类型：用于构造任务级 algos（新协议 route 按 type 展开点表）
};

struct ChannelPlan {
    std::string channelSn;
    std::string sipId;
    std::map<int, std::vector<PresetInfo>> byPreset;   // 物理 presetSn -> 业务点
};

std::unordered_map<std::string, int> loadCameraMap(const std::string& path) {
    std::unordered_map<std::string, int> out;
    if (path.empty()) return out;
    JsonPtr j = Json::parse(readText(path));
    if (!j || !j->isArray()) return out;
    for (std::size_t i = 0; i < j->size(); ++i) {
        Json& e = (*j)[i];
        const std::string ch = e["businessChannel"].asString("");
        const int local = static_cast<int>(e["channel"].asInt(0));
        if (!ch.empty() && local > 0) out[ch] = local;
    }
    return out;
}

int localChannelOf(const std::string& channelSn,
                   const std::unordered_map<std::string, int>& cameraMap) {
    const auto it = cameraMap.find(channelSn);
    if (it != cameraMap.end()) return it->second;
    // 没有 camera.json 时按 340200...000N 的尾号兜底。
    if (channelSn.size() >= 4) {
        try {
            const int n = std::stoi(channelSn.substr(channelSn.size() - 4));
            if (n >= 1 && n <= 8) return n;
        } catch (...) {}
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    std::string imageDir = argc > 1 ? argv[1] : "";
    std::string calPath  = argc > 2 ? argv[2] : "";
    std::string modelPath = argc > 3 ? argv[3] : "";
    std::string cameraPath = argc > 4 ? argv[4] : "";
    std::string standardDir = argc > 5 ? argv[5] : "";

    // 统一配置模式：iotbox_replay --config <config.json> <imageDir>
    // 回放复用生产同一套 config/camera/model/calibration/standard，不再手拼四个路径。
    const bool configMode = argc > 1 && std::string(argv[1]) == "--config";
    if (configMode) {
        if (argc < 4) {
            std::fprintf(stderr, "usage: %s --config <config.json> <imageDir>\n", argv[0]);
            return 2;
        }
        AppConfig ac;
        std::string err;
        if (!loadAppConfig(argv[2], ac, err)) {
            std::fprintf(stderr, "[replay] config load failed: %s\n", err.c_str());
            return 3;
        }
        imageDir    = argv[3];
        calPath     = ac.calibrationPath;
        modelPath   = ac.modelPath;
        cameraPath  = ac.cameraPath;
        standardDir = ac.standardRoot;
        std::printf("[replay] unified config=%s\n", ac.configPath.c_str());
    }

    if (imageDir.empty() || calPath.empty() || modelPath.empty()) {
        std::fprintf(stderr,
            "usage: %s <imageDir> <calibration.json> <model.json> [camera.json] [standardDir]\n"
            "       %s --config <config.json> <imageDir>\n",
            argv[0], argv[0]);
        return 2;
    }

    // —— 模型配置 ——
    JsonPtr mj = Json::parse(readText(modelPath));
    if (!mj) { std::fprintf(stderr, "[replay] bad model.json: %s\n", modelPath.c_str()); return 3; }
    RknnInspectorConfig ic;
    ic.meterModel   = jsonStr(mj, "meter_model_path");
    ic.pointerModel = jsonStr(mj, "meter_pointer_model_path");
    ic.boxOpenModel = jsonStr(mj, "box_open_model_path");
    ic.brokenGlassModel = jsonStr(mj, "broken_glass_model_path");

    // model.json 里的模型路径是按 config 目录写的相对路径（如 ../models/x.rknn）。
    // 之前直接交给 RknnModel::load，按 cwd 解析，必须 cd config 才能跑；
    // 这里统一按 model.json 自己所在的目录解析并转绝对路径，从任何 cwd 启动都对。
    {
        const fs::path modelDir = fs::path(modelPath).parent_path();
        auto resolveModel = [&modelDir](std::string& p) {
            if (p.empty()) return;
            const fs::path q(p);
            if (q.is_absolute()) return;
            p = fs::absolute(modelDir / q).string();
        };
        resolveModel(ic.meterModel);
        resolveModel(ic.pointerModel);
        resolveModel(ic.boxOpenModel);
        resolveModel(ic.brokenGlassModel);
    }

    // —— 标定: 按 channelSn+presetSn 建“物理预置位 -> 业务点”表 ——
    JsonPtr cals = Json::parse(readText(calPath));
    if (!cals || !cals->isArray()) {
        std::fprintf(stderr, "[replay] bad calibration: %s\n", calPath.c_str());
        return 4;
    }
    const auto cameraMap = loadCameraMap(cameraPath);
    std::map<std::string, ChannelPlan> plans;
    for (std::size_t i = 0; i < cals->size(); ++i) {
        Json& cj = (*cals)[i];
        const std::string ch = cj["channelSn"].asString("");
        if (ch.empty()) continue;
        const int preset = static_cast<int>(cj["presetSn"].asInt(0));
        const int bus = static_cast<int>(cj["busId"].asInt(preset));
        const std::string name = cj["name"].asString("预置位" + std::to_string(bus));
        const std::string sip = cj["deviceSn"].asString("replay");
        const int type = static_cast<int>(cj["type"].asInt(0));

        auto& plan = plans[ch];
        plan.channelSn = ch;
        if (plan.sipId.empty()) plan.sipId = sip;
        auto& vec = plan.byPreset[preset];
        bool exists = false;
        for (const auto& p : vec) if (p.busId == bus) { exists = true; break; }
        if (!exists) vec.push_back(PresetInfo{bus, name, type});
    }

    // —— 扫描图片，填 ReplayNvrDevice 的 channel+preset 映射 ——
    std::vector<std::pair<std::string, fs::path>> files;
    for (const auto& e : fs::directory_iterator(imageDir)) {
        if (!e.is_regular_file()) continue;
        const std::string ext = e.path().extension().string();
        if (ext != ".jpg" && ext != ".jpeg" && ext != ".JPG" && ext != ".JPEG") continue;
        files.emplace_back(e.path().stem().string(), e.path());
    }
    std::sort(files.begin(), files.end());

    ReplayNvrDevice* cam = nullptr;
    auto dev = std::make_unique<ReplayNvrDevice>(64, 512 * 1024);
    cam = dev.get();

    DeviceConfig dc;
    dc.id = 7101;
    dc.name = "replay-nvr";
    dc.type = DeviceType::NVR;
    cam->open(dc);

    DeviceManager devices;
    devices.registerDevice(std::move(dev));
    DeviceControlService control;
    control.attach(&devices);

    // —— 标定装载到编排器 ——
    RuntimeManager rt;
    DefaultProfileProvider prof;
    ResourceProfileSet ps = prof.forPlatform(PlatformId::RK3588);
    ps.detect.thread.initThreads = 1;          // 回放先用单线程，避免 RKNN context 共享
    rt.init(ps);

    MessageBus bus;
    UploadWorker uploadWorker;
    ReportUnit reportUnit;
    InspectionOrchestrator orch;
    orch.configure(ps.orchestrator);
    orch.init(rt);
    orch.attach(rt, &devices, &bus, &control);
    reportUnit.configure(ps.orchestrator);
    reportUnit.init(rt);
    reportUnit.attachBus(&bus);
    reportUnit.attachUploadWorker(&uploadWorker);
    orch.setReportUnit(&reportUnit);
    orch.setReportToken("replay");

    for (auto& kv : plans) {
        const int local = localChannelOf(kv.first, cameraMap);
        if (local <= 0) continue;
        orch.setChannelMap(kv.first, local);
    }

    if (!standardDir.empty()) {
        // 标准图根目录也绝对化: calibration 里的 standardImg 只是个 hash 文件名，
        // 拼到相对路径上会跟着 cwd 漂。
        if (fs::path(standardDir).is_relative())
            standardDir = fs::absolute(standardDir).string();
        orch.setStandardRoot(standardDir);
        std::printf("[replay] standard image root: %s\n", standardDir.c_str());
    } else {
        std::printf("[replay] no standardDir, offset stays 0\n");
    }

    // 标定装载：逐条从原始 JSON 建 YyCalibration
    for (std::size_t i = 0; i < cals->size(); ++i) {
        Json& cj = (*cals)[i];
        const std::string ch = cj["channelSn"].asString("");
        const int local = localChannelOf(ch, cameraMap);
        if (local <= 0) continue;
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
        orch.setCalibration(local, cal.busId, cal);
    }

    // —— 图片 -> 设备映射；同时按实际存在的图片裁剪任务 ——
    std::map<std::string, std::map<int, std::string>> chosen;   // channelSn -> preset -> path
    for (const auto& f : files) {
        std::string ch;
        int preset = 0;
        if (!parseImageName(f.first, ch, preset)) continue;
        if (plans.find(ch) == plans.end()) continue;
        if (plans[ch].byPreset.find(preset) == plans[ch].byPreset.end()) continue;
        if (chosen[ch].find(preset) != chosen[ch].end()) continue;   // 同一 preset 取第一张
        chosen[ch][preset] = f.second.string();
    }
    for (auto& kv : chosen) {
        const int local = localChannelOf(kv.first, cameraMap);
        if (local <= 0) continue;
        for (auto& p : kv.second) cam->setImage(local, p.first, p.second);
    }

    if (cam->imageCount() == 0) {
        std::fprintf(stderr, "[replay] no matching images under %s\n", imageDir.c_str());
        return 5;
    }
    std::printf("[replay] images mapped: %zu\n", cam->imageCount());

    // —— 真 RKNN 推理 ——
    RknnInspector inspector;
    std::string err;
    if (!inspector.load(ic, err)) {
        std::fprintf(stderr, "[replay] inspector load failed: %s\n", err.c_str());
        return 6;
    }
    // 与生产装配一致：按实际加载的模型过滤标定类型，避免无模型类型产出“未检出”假结论。
    orch.setSupportedTypes(inspector.supportedTypeMask());

    HikConfig hik;
    hik.captureWidth = 960;
    hik.captureHeight = 540;
    hik.dwellMs = 0;
    hik.maxRetries = 1;
    hik.clarityThreshold = 0;

    // 一个采集单元只服务一条本地通道；这里按回放里出现的最大通道号建 N 个，
    // 共享同一个 ReplayNvrDevice/FrameBlockPool（设备内部 current_[channel] 已按通道隔离）。
    EccOffsetEstimator offsetEstimator;
    ReportImageEncoder imageEncoder;         // 报告配图: 与生产同口径出真图, 便于验证 image 字段
    reportUnit.setImageEncoder(&imageEncoder);
    int maxLocal = 1;
    for (const auto& ch : chosen) maxLocal = std::max(maxLocal, localChannelOf(ch.first, cameraMap));
    std::vector<std::unique_ptr<YyCaptureUnit>> caps;
    std::vector<YyCaptureUnit*> capPtrs;
    for (int ch = 1; ch <= maxLocal; ++ch) {
        auto c = std::make_unique<YyCaptureUnit>();
        c->configure(ps.stream);
        c->init(rt);
        c->attach(&devices, &control, dc.id, &cam->pool(), hik, &orch, &offsetEstimator);
        capPtrs.push_back(c.get());
        caps.push_back(std::move(c));
    }

    YyInferUnit inf;
    inf.configure(ps.detect);
    inf.init(rt);
    inf.attach(&cam->pool(), &inspector, &orch);
    orch.attachInspectionUnits(capPtrs, &inf);

    std::size_t reports = 0;
    bus.subscribe(topics::kCmdInspection, [&orch](const Message& m) { orch.submit(m); });
    bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) {
        ++reports;
        // base64 配图一条上百 KB: 默认打摘要(长度), IOTBOX_PRINT_REPORT=1 才转全文
        const std::string dump = m.payload.json ? m.payload.json->dump() : std::string("{}");
        if (std::getenv("IOTBOX_PRINT_REPORT")) {
            std::printf("[replay report] %s\n", dump.c_str());
        } else {
            std::size_t imgLen = 0;
            if (m.payload.json
                && (*m.payload.json)["result"].isArray()
                && (*m.payload.json)["result"].size() > 0) {
                imgLen = (*m.payload.json)["result"][0].at("image").asString("").size();
            }
            std::printf("[replay report] %zu bytes, image=%zu chars\n", dump.size(), imgLen);
        }
    });

    for (auto& c : caps) c->start();
    inf.start();
    uploadWorker.start();
    reportUnit.start();
    orch.start();

    // —— 生成归一 cmd JSON；只包含真实有图的 预置位/业务点 ——
    // 新协议 route 以任务级 algos 掩码按标定 type 展开点表，因此：
    //   默认模式：一个物理预置位生成一条单预置位任务，algos 只带该位第一个可用业务点的类型，
    //             等价于旧行为“每个物理位只取第一个业务点”；
    //   IOTBOX_REPLAY_ALL=1：每通道一条任务，algos 取该通道所选预置位全部类型并集，
    //             按 calibration.json 展开全部业务点。
    Json cmdJson = Json::object();
    cmdJson["message_id"] = Json("replay");
    const bool allPoints = std::getenv("IOTBOX_REPLAY_ALL") != nullptr;
    const unsigned supported = inspector.supportedTypeMask();
    Json tasks = Json::array();
    auto addAlgo = [](Json& algos, std::vector<std::string>& seen, int type) {
        const std::string name = InspectionJudge::algoNameOfType(type);
        if (name.empty()) return false;
        if (std::find(seen.begin(), seen.end(), name) == seen.end()) {
            seen.push_back(name);
            algos.push_back(Json(name));
        }
        return true;
    };
    auto makePresetJson = [](int sn, const PresetInfo& b) {
        Json o = Json::object();
        o["presetId"] = Json(static_cast<std::int64_t>(sn));
        o["presetBusId"] = Json(std::to_string(b.busId));
        o["presetName"] = Json(b.name);
        return o;
    };
    for (auto& ch : chosen) {
        const std::string& channelSn = ch.first;
        auto& plan = plans[channelSn];
        const std::string sip = plan.sipId.empty() ? "replay" : plan.sipId;
        if (allPoints) {
            Json t = Json::object();
            t["taskName"] = Json("replay");
            t["alarmUpload"] = Json("");
            t["cameraSipId"] = Json(sip);
            t["cameraChannel"] = Json(channelSn);
            Json algos = Json::array();
            std::vector<std::string> seenAlgos;
            Json presets = Json::array();
            for (auto& p : ch.second) {
                const auto it = plan.byPreset.find(p.first);
                if (it == plan.byPreset.end() || it->second.empty()) continue;
                bool anySupported = false;
                for (const auto& b : it->second) {
                    addAlgo(algos, seenAlgos, b.type);   // 保留校准类型，route 再按 inspector 能力过滤
                    if (b.type > 0 && (supported & (1u << b.type))) anySupported = true;
                }
                if (!anySupported) continue;
                presets.push_back(makePresetJson(p.first, it->second.front()));
            }
            if (presets.size() > 0 && algos.size() > 0) {
                t["algos"] = algos;
                t["presetCount"] = Json(static_cast<std::int64_t>(presets.size()));
                t["presets"] = presets;
                tasks.push_back(t);
            } else {
                std::fprintf(stderr, "[replay] channel %s: no supported calibrated point -> task skipped\n",
                             channelSn.c_str());
            }
        } else {
            std::size_t taskNo = 0;
            for (auto& p : ch.second) {
                const auto it = plan.byPreset.find(p.first);
                if (it == plan.byPreset.end() || it->second.empty()) continue;
                const PresetInfo* pick = nullptr;
                for (const auto& b : it->second) {
                    if (b.type > 0 && (supported & (1u << b.type)) &&
                        !InspectionJudge::algoNameOfType(b.type).empty()) {
                        pick = &b;
                        break;
                    }
                }
                if (!pick) {
                    // 兼容没设 supportedTypes 的旧场景，再退到任意可映射类型；模型不支持时由 route 过滤。
                    for (const auto& b : it->second) {
                        if (!InspectionJudge::algoNameOfType(b.type).empty()) { pick = &b; break; }
                    }
                }
                if (!pick) {
                    std::fprintf(stderr, "[replay] channel %s preset %d: no valid business type -> skipped\n",
                                 channelSn.c_str(), p.first);
                    continue;
                }
                Json t = Json::object();
                t["taskName"] = Json("replay-p" + std::to_string(p.first) + "-" + std::to_string(taskNo++));
                t["alarmUpload"] = Json("");
                t["cameraSipId"] = Json(sip);
                t["cameraChannel"] = Json(channelSn);
                Json algos = Json::array();
                algos.push_back(Json(InspectionJudge::algoNameOfType(pick->type)));
                Json presets = Json::array();
                presets.push_back(makePresetJson(p.first, *pick));
                t["algos"] = algos;
                t["presetCount"] = Json(static_cast<std::int64_t>(presets.size()));
                t["presets"] = presets;
                tasks.push_back(t);
            }
        }
    }
    cmdJson["tasks"] = tasks;
    const int expected = [&]() {
        int n = 0;
        for (std::size_t i = 0; i < tasks.size(); ++i) n += static_cast<int>(tasks[i]["presets"].size());
        return n;
    }();

    if (expected == 0) {
        std::fprintf(stderr, "[replay] no executable presets\n");
        return 7;
    }
    std::printf("[replay] executing %d preset(s) in %zu task(s), allPoints=%d\n",
                expected, tasks.size(), allPoints ? 1 : 0);

    const auto t0 = std::chrono::steady_clock::now();
    Message cmd;
    cmd.type = MsgType::COMMAND;
    cmd.payload.topic = topics::kCmdInspection;
    cmd.payload.json = makeJson(cmdJson);
    bus.publish(cmd);
    // 回放不 goto、不 dwell：单预置位 ≈1s（解码 + 推理 + 判定）；
    // 固定 10s 给拆 Route/首条入队。封顶 580s 只是"别无限等"的兜底，DONE 会提前 break。
    static constexpr int kPerPresetMs  = 1000;
    static constexpr int kBatchFixedMs = 10000;
    static constexpr int kWaitCapMs    = 580000;
    const int waitMs = std::min(kWaitCapMs, kBatchFixedMs + expected * kPerPresetMs);
    for (int i = 0; i < waitMs / 100; ++i) {
        if (orch.phase() == InspPhase::DONE) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    const auto t1 = std::chrono::steady_clock::now();
    const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    if (orch.phase() == InspPhase::DONE) {
        reportUnit.waitIdle(5000);
        uploadWorker.waitIdle(5000);
    }

    std::printf("[replay] phase=%d reports=%zu processed=%zu aborted=%zu elapsed=%lldms\n",
                static_cast<int>(orch.phase()), reports, orch.processedCount(),
                orch.abortedCount(), ms);

    orch.requestStop();
    for (auto& c : caps) c->stop();
    inf.stop();
    orch.stop();
    reportUnit.stop();
    uploadWorker.stop();
    cam->close();
    return reports > 0 ? 0 : 8;
}
