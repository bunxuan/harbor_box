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
#include <cstdlib>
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

    // 周期指标输出间隔（毫秒）：默认 30s；IOTBOX_METRICS_INTERVAL_MS=0 可关闭周期输出，收尾仍输出一次。
    long long metricsIntervalMs = 30000;
    if (const char* env = std::getenv("IOTBOX_METRICS_INTERVAL_MS")) {
        char* end = nullptr;
        const long long v = std::strtoll(env, &end, 10);
        if (end != env && v >= 0) metricsIntervalMs = v;
    }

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
    opt.dryRun     = dryRun;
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
    // 报告配图能力由入口挂给 ReportUnit（lab 只打印，不需要）
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
    a.reportUnit.setImageEncoder(&a.reportImage);
#endif

    // —— 6) L1/IPC：任务 JSON 走 YongYaoCodec；报告走 HTTP egress ——
    AuthService auth;
    auth.allowConnection(99);               // 永耀平台长连接不带 JWT
    PresentationLayer layer;
    // 一次性 task 模式不配置 MQTT，避免配置了有效 broker 时误接收线上命令；
    //   --mqtt 常驻模式才装载 MQTT 配置并连接。egress HTTP 出站两种模式都启动。
    layer.init(mqttMode ? cfg.configJson : JsonPtr{}, &bus, &auth);
    layer.setReportToken(cfg.token);
    // 下行只一套协议(2026-12 现场新格式)，YongYaoCodec 由 PresentationLayer 内置持有
    layer.trustInbound(cfg.mqttTopic);

    CurlCliHttpClient curlHttp(10);
    RecordingHttpClient recordingHttp;
    IHttpClient* http = dryRun ? static_cast<IHttpClient*>(&recordingHttp) : &curlHttp;
    layer.setHttpClient(http);

    std::size_t reports = 0;
    bus.subscribe(topics::kCmdInspection, [&orch](const Message& m) { orch.submit(m); });
    bus.subscribe(topics::kCmdSnapshot,   [&orch](const Message& m) { orch.submit(m); });   // 图片采集(只传图, 不判定)
    bus.subscribe(topics::kCmdInspectionStop, [&orch](const Message&) { orch.requestStop(); });
    bus.subscribe(topics::kEvtInspectionReport, [&](const Message& m) {
        ++reports;
        layer.enqueueEgress(m);
    });

    // —— 7) 任务解码（--task 模式先跑一单；--mqtt 模式等 broker 下发） ——
    int expected = 0;
    bool snapshotTask = false;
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
            // 也接受已经归一好的 cmd/inspection 或 cmd/snapshot JSON，现场排障时不用再包一层 event。
            cmd.type = MsgType::COMMAND;
            cmd.payload.json = direct;
            const std::string ev = (*direct)["event"].asString("");
            bool snap = (ev == "/snapshot_task_config");
            Json& tasks = (*direct)["tasks"];
            if (!snap && tasks.isArray() && tasks.size() > 0) {
                Json& t0 = tasks[0];
                // 归一 snapshot task: taskName/cameraSipId/cameraChannel/uploadUrl，没有 presets/alarmUpload。
                snap = t0.has("uploadUrl") && !t0.has("alarmUpload") && !t0.has("presets");
            }
            cmd.payload.topic = snap ? topics::kCmdSnapshot : topics::kCmdInspection;
        } else {
            YongYaoCodec codec;
            codec.feed(raw);
            if (!codec.decode(cmd)) {
                logx::warn("", "[inspect] task decode failed: %s\n", taskPath.c_str());
                return 5;
            }
        }
        if (!cmd.payload.json) {
            logx::warn("", "[inspect] task has no JSON payload\n");
            return 5;
        }
        snapshotTask = (cmd.payload.topic == topics::kCmdSnapshot);
        Json& tasks = (*cmd.payload.json)["tasks"];
        if (!snapshotTask) {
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
                logx::warn("", "[inspect] inspection task has no presets\n");
                return 5;
            }
        } else {
            logx::info("", "[inspect] snapshot task: capture all calibrated presets of mapped cameras\n");
        }
    }

    for (auto& c : a.caps) c->start();
    a.inf->start();
    a.uploadWorker.start();
    a.reportUnit.start();
    orch.start();
    layer.start();
    if (cmd.payload.json) bus.publish(cmd);

    bool timedOut = false;
    auto lastMetricsAt = std::chrono::steady_clock::now();
    auto maybeLogMetrics = [&] {
        if (metricsIntervalMs <= 0) return;
        const auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastMetricsAt).count() >= metricsIntervalMs) {
            a.logMetrics("metrics");
            lastMetricsAt = now;
        }
    };
    if (mqttMode) {
        // 常驻: MQTT 收包 -> L1 解码 -> bus -> Orchestrator, 每次任务异步跑, 不占网络线程。
        logx::info("", "[inspect] mqtt mode: topic=%s, waiting for task (Ctrl-C to quit)\n",
                    cfg.mqttTopic.c_str());
        if (cmd.payload.json) logx::info("", "[inspect] preloaded task=%s published\n", taskPath.c_str());
        while (!gStop.load()) {
            std::this_thread::sleep_for(200ms);
            maybeLogMetrics();
        }
    } else {
        // 不再硬封顶 290s：总预算按物理预置位估算（含驻留/抓图重试/推理），另加无进展看门狗；
        //   snapshot 无 presets 清单，按长时间总兜底 + 无进展超时收口。
        const std::int64_t dwellMs = std::max(0, a.hik.dwellMs);
        const std::int64_t retries = std::max(1, a.hik.maxRetries);
        const std::int64_t perPresetMs = dwellMs + retries * 12000 + 15000; // goto/dwell + 抓图重试 + ECC/推理余量
        const std::int64_t totalBudgetMs = snapshotTask
            ? 2LL * 60 * 60 * 1000                            // snapshot: 2h 总兜底
            : std::max<std::int64_t>(60000,
                  static_cast<std::int64_t>(std::max(1, expected)) * perPresetMs + 30000);
        const std::int64_t idleBudgetMs = std::max<std::int64_t>(60000,
            dwellMs * 3 + retries * 12000 + 60000);
        const auto startedAt = std::chrono::steady_clock::now();
        const auto totalDeadline = startedAt + std::chrono::milliseconds(totalBudgetMs);
        auto idleDeadline = startedAt + std::chrono::milliseconds(idleBudgetMs);
        auto sameProgress = [](const InspectionProgress& x, const InspectionProgress& y) {
            return x.phase == y.phase && x.total == y.total && x.judged == y.judged &&
                   x.skipped == y.skipped && x.processed == y.processed &&
                   x.reports == y.reports && x.aborted == y.aborted;
        };
        InspectionProgress prev = orch.progress();
        logx::info("", "[inspect] task=%s snapshot=%d presets=%d total_budget=%lldms idle_budget=%lldms...\n",
                   taskPath.c_str(), snapshotTask ? 1 : 0, expected,
                   static_cast<long long>(totalBudgetMs), static_cast<long long>(idleBudgetMs));
        for (;;) {
            const InspectionProgress p = orch.progress();
            if (p.phase == InspPhase::DONE) break;
            const auto now = std::chrono::steady_clock::now();
            if (!sameProgress(p, prev)) {
                prev = p;
                idleDeadline = now + std::chrono::milliseconds(idleBudgetMs);
            }
            if (now >= totalDeadline || now >= idleDeadline) {
                timedOut = true;
                logx::warn("", "[inspect] wait timeout (%s), phase=%d processed=%zu skipped=%zu\n",
                           (now >= totalDeadline) ? "total budget" : "no progress",
                           static_cast<int>(p.phase), p.processed, p.skipped);
                break;
            }
            std::this_thread::sleep_for(100ms);
            maybeLogMetrics();
        }
        const InspectionProgress p = orch.progress();
        if (p.phase == InspPhase::DONE) {
            // DONE 只表示判定完成且报告任务已交给 ReportUnit；一次性入口退出前等待
            //   ReportUnit 编完/发完平台报告，再等图片上传队列排空（超时则停机时取消剩余项）。
            if (!a.reportUnit.waitIdle(5000)) {
                logx::warn("", "[inspect] report unit still busy before shutdown: pending=%zu\n",
                           a.reportUnit.pendingCount());
            }
            if (!a.uploadWorker.waitIdle(5000)) {
                logx::warn("", "[inspect] image upload still busy before shutdown: queued=%zu bytes=%zu\n",
                           a.uploadWorker.queuedCount(), a.uploadWorker.queuedBytes());
            }
        }
    }

    const InspectionProgress finalP = orch.progress();
    logx::info("", "[inspect] phase=%d total=%zu processed=%zu skipped=%zu reports=%zu aborted=%zu\n",
                static_cast<int>(finalP.phase), finalP.total, finalP.processed,
                finalP.skipped, finalP.reports, finalP.aborted);
    logx::info("", "[inspect] report unit req(queued/processed/dropped)=%zu/%zu/%zu generated=%zu encodeFailed=%zu uploadReq(queued/rejected)=%zu/%zu\n",
                a.reportUnit.requestsQueued(), a.reportUnit.requestsProcessed(),
                a.reportUnit.requestsDropped(), a.reportUnit.reportsGenerated(),
                a.reportUnit.encodeFailed(), a.reportUnit.uploadRequestsQueued(),
                a.reportUnit.uploadRequestsRejected());
    logx::info("", "[inspect] uploads queued/ok/failed/dropped=%zu/%zu/%zu/%zu\n",
                a.uploadWorker.queuedCount(), a.uploadWorker.successCount(),
                a.uploadWorker.failureCount(), a.uploadWorker.droppedCount());
    int exitCode = 0;
    if (!mqttMode) {
        // 成功判据：正常终态、确实完成过判定/截图，且无失败跳过/中止；超时或空跑均视为失败。
        if (timedOut || finalP.phase != InspPhase::DONE || finalP.processed == 0 ||
            finalP.skipped > 0 || finalP.aborted > 0) {
            exitCode = 6;
        }
    }

    // 关闭顺序：停入站(MQTT) -> 取消任务 -> 停采图/推理(不再产生新事件) -> 停编排者(排空输入) ->
    //   停 ReportUnit(处理当前并取消/归还残留帧) -> 停 UploadWorker -> 排空 egress -> 停设备/释放帧池。
    //   两条出口都晚于生产者停止，避免最终报告/图片在停机路上被截断。
    layer.stopInbound();
    orch.requestStop();
    for (auto& c : a.caps) c->stop();
    a.inf->stop();
    orch.stop();
    a.reportUnit.stop();
    a.uploadWorker.stop();
    layer.stop();
    devices.stopAll();
    // 收尾统一输出一次最终指标（含停机前排空/取消后的队列计数）。
    a.logMetrics("metrics");
    if (dryRun) {
        logx::info("", "[inspect] dry-run HTTP post count=%zu last_url=%s\n",
                    recordingHttp.postCount(),
                    recordingHttp.lastUrl.empty() ? "-" : recordingHttp.lastUrl.c_str());
        if (auto* rec = dynamic_cast<RecordingImageUploader*>(a.uploader.get())) {
            logx::info("", "[inspect] dry-run image uploads count=%zu last_url=%s\n",
                       rec->count, rec->lastUrl.empty() ? "-" : rec->lastUrl.c_str());
        }
    }
    return exitCode;
}
