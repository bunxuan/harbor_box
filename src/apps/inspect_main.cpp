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
#include "inspection_assembly.h"

#include "iotbox/core/json.h"
#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"
#include "iotbox/presentation/yongyao_codec.h"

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

} // namespace

int main(int argc, char** argv) {
    // 位置参数按出现顺序绑定: 第 1 个非 - 开头 = config, 第 2 个 = task.json。
    // flag 放在前面也成立(`--mqtt cfg.json` 不会再被当成文件路径)。
    std::string configPath;
    std::string taskPath;
    bool dryRun = false;
    bool mqttMode = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--dry-run") dryRun = true;
        else if (a == "--mqtt") mqttMode = true;
        else if (!a.empty() && a[0] != '-') {
            if (configPath.empty()) configPath = a;
            else if (taskPath.empty()) taskPath = a;
            else {
                logx::warn("", "[inspect] 多余的位置参数: %s\n", a.c_str());
                return 2;
            }
        }
        else {
            logx::warn("", "[inspect] unknown arg: %s\n", a.c_str());
            return 2;
        }
    }
    if (configPath.empty()) {
        logx::warn("",
                     "usage: %s <config.json> [<task.json>] [--mqtt] [--dry-run]\n"
                     "  <task.json>  先跑一单(永耀原始 payload)\n"
                     "  --mqtt       常驻: 连 config 里的 mqtt_ip, 订阅 mqtt_topic, 等平台下发\n"
                     "  --dry-run    报告用 RecordingHttpClient, 不真 POST\n",
                     argv[0]);
        return 2;
    }
    if (taskPath.empty() && !mqttMode) {
        logx::warn("", "[inspect] need <task.json> or --mqtt\n");
        return 2;
    }
    std::signal(SIGINT, iotboxInspectSignal);
    std::signal(SIGTERM, iotboxInspectSignal);

    // —— 1) 先只读一次配置拿 log_file，让装配期的日志也能落盘 ——
    std::string err;
    {
        AppConfig boot;
        if (loadAppConfig(configPath, boot, err) && !boot.logFile.empty()) {
            if (!logx::setFile(boot.logFile.c_str(), boot.logMaxBytes, boot.logBackups))
                logx::warn("", "[inspect] log file open failed: %s", boot.logFile.c_str());
        }
    }

    // —— 2) 装配：配置/NVR/Runtime/Orchestrator/RKNN/采图/推理 ——
    apps::AssemblyOptions opt;
    opt.configPath = configPath;
    opt.wantRknn   = true;
    opt.deviceName = "production-nvr";

    apps::InspectionAssembly a;
    if (!a.build(opt, err)) {
        logx::warn("", "[inspect] %s", err.c_str());
        return 3;
    }
    AppConfig& cfg = a.cfg;
    MessageBus& bus = a.bus;
    InspectionOrchestrator& orch = a.orch;
    DeviceManager& devices = a.devices;

    logx::info("", "[inspect] mqtt topic=%s, model platform=%s",
               cfg.mqttTopic.c_str(), cfg.platform.c_str());
    // 报告配图能力由入口挂上（lab 只打印，不需要）
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
    orch.setImageEncoder(&a.reportImage);
#endif

    // —— 6) L1/IPC：任务 JSON 走 YongYaoCodec；报告走 HTTP egress ——
    AuthService auth;
    auth.allowConnection(99);               // 永耀平台长连接不带 JWT
    PresentationLayer layer;
    layer.init(cfg.configJson, &bus, &auth);
    layer.setReportToken(cfg.token);
    layer.trustInbound(ProtocolId::MQTT, cfg.mqttTopic);
    // 下行只一套协议(2026-12 现场新格式)，不再按配置切版本
    layer.codecs().add(std::make_shared<YongYaoCodec>());

    CurlCliHttpClient curlHttp(10);
    RecordingHttpClient recordingHttp;
    IHttpClient* http = dryRun ? static_cast<IHttpClient*>(&recordingHttp) : &curlHttp;
    layer.setHttpClient(http);

    std::size_t reports = 0;
    bus.subscribe(topics::kCmdInspection, orch.inputQueue());
    bus.subscribe(topics::kCmdSnapshot,   orch.inputQueue());   // 图片采集(只传图, 不判定)
    bus.subscribe(topics::kCmdSilent,     orch.inputQueue());   // 静默检测采集(传图 + result_text)
    bus.subscribe(topics::kCmdInspectionStop, [&orch](const Message&) { orch.requestStop(); });
    bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) {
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
            cmd.payload.topic = topics::kCmdInspection;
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

    for (auto& c : a.caps) c->start();
    a.inf->start();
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
        const int waitMs = std::min(290000, expected * (a.hik.dwellMs + 5000) + 10000);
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
    for (auto& c : a.caps) c->stop();
    a.inf->stop();
    devices.stopAll();
    return orch.reportCount() > 0 ? 0 : 6;
}
