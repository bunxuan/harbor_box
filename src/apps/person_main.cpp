// person_main.cpp — 人员业务常驻入口
//
// 一条链路：每 interval 投一拍 tick -> PersonOrchestrator 抓一轮 -> 双模型 -> 三类告警
//           -> 组 cameraAlarm JSON -> L1 egress 线程 POST。
// 用法: iotbox_person_main <person.json> [--once] [--frames N] [--interval MS]
//                          [--dump-dir DIR] [--dry-run]
//   --once        只跑一轮（联调用，不常驻），等价 --frames 1
//   --frames N    跑 N 轮后退出（每轮之间等 interval）
//   --interval MS 临时覆盖配置里的 interval_ms
//   --dump-dir    每轮把带框帧落成 jpg（联调用，生产不传）
//   --dry-run     上报用 RecordingHttpClient，不真 POST
#include "iotbox/core/json.h"
#include "iotbox/core/runtime.h"
#include "iotbox/business/person/person_config.h"
#include "iotbox/business/person/person_orchestrator.h"
#include "iotbox/presentation/presentation.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

using namespace iotbox;

namespace {
std::atomic<bool> gStop{false};
void onSignal(int) { gStop.store(true); }

// person 只有"周期一拍 + 一个出口"，不复用巡检的整张画像，只给 Orchestrator 档
// 一条深度为 1 的队列：上一拍还在跑时这一拍直接丢（等于旧 loop 的 next = now，不补跑）。
ResourceProfileSet personProfile() {
    ResourceProfileSet ps;
    ps.platform = PlatformId::GENERIC;
    UnitProfile up;
    up.kind = UnitKind::ORCHESTRATOR;
    up.queue.blockSize = 1;
    up.queue.maxBlocks = 1;
    up.queue.drop     = DropPolicy::DISCARD_OLDEST;
    up.thread.initThreads = 1;
    ps.orchestrator = up;
    return ps;
}
} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <person.json> [--once] [--frames N] [--interval MS] "
                             "[--dump-dir DIR] [--dry-run]\n", argv[0]);
        return 2;
    }
    const std::string cfgPath = argv[1];
    bool once = false;
    bool dryRun = false;
    int frames = 0;
    std::string dumpDir;
    int intervalOverride = 0;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--once") once = true;
        else if (a == "--dry-run") dryRun = true;
        else if (a == "--frames" && i + 1 < argc) frames = std::atoi(argv[++i]);
        else if (a == "--dump-dir" && i + 1 < argc) dumpDir = argv[++i];
        else if (a == "--interval" && i + 1 < argc) intervalOverride = std::atoi(argv[++i]);
        else { std::fprintf(stderr, "[person] unknown arg: %s\n", a.c_str()); return 2; }
    }
    if (frames <= 0 && once) frames = 1;

    JsonPtr root;
    std::string err;
    if (!loadJsonFromFile(cfgPath, root, err)) {
        std::fprintf(stderr, "[person] %s\n", err.c_str());
        return 1;
    }

    PersonOptions opt;
    opt.nvrIp   = root->at("nvr_ip").asString("");
    opt.nvrUser = root->at("nvr_username").asString("admin");
    opt.nvrPass = root->at("nvr_password").asString("");
    opt.captureWidth  = static_cast<int>(root->at("capture_width").asInt(960));
    opt.captureHeight = static_cast<int>(root->at("capture_height").asInt(540));
    opt.framePoolBytes = static_cast<std::size_t>(
                            root->at("frame_pool_bytes").asInt(512 * 1024));
    opt.reportUrl = root->at("report_url").asString("");
    opt.token     = root->at("token").asString("");
    opt.sip       = root->at("sip").asString("");

    const int intervalMs = intervalOverride > 0
                               ? intervalOverride
                               : static_cast<int>(root->at("interval_ms").asInt(30000));

    if (opt.nvrIp.empty() || opt.nvrPass.empty()) {
        std::fprintf(stderr, "[person] nvr_ip / nvr_password 未配置\n");
        return 1;
    }

    Json& channels = (*root)["channels"];
    if (!channels.isArray() || channels.size() == 0) {
        std::fprintf(stderr, "[person] channels[] 为空\n");
        return 1;
    }
    for (std::size_t i = 0; i < channels.size(); ++i) {
        Json& c = channels[i];
        PersonChannelCfg ch;
        ch.channel = static_cast<int>(c.at("channel").asInt(0));
        ch.businessChannel = c.at("businessChannel").asString("");
        if (ch.channel <= 0 || ch.businessChannel.empty()) {
            std::fprintf(stderr, "[person] channels[%zu] 缺 channel/businessChannel\n", i);
            return 1;
        }
        opt.channels.push_back(std::move(ch));
    }

    if (!parsePersonInspectorConfig(*root, opt.inspector, err)) {
        std::fprintf(stderr, "[person] %s\n", err.c_str());
        return 1;
    }

    // —— 装配：Runtime + 总线 + L1 出口 + PersonOrchestrator ——
    RuntimeManager rt;
    rt.init(personProfile());

    MessageBus bus;
    PresentationLayer layer;
    JsonPtr noConfig;                       // person 不订 MQTT/HTTP 入站，只要 egress 线程
    layer.init(noConfig, &bus, nullptr);

    CurlCliHttpClient curlHttp(15);
    RecordingHttpClient recordingHttp;
    IHttpClient* http = dryRun ? static_cast<IHttpClient*>(&recordingHttp) : &curlHttp;
    layer.setHttpClient(http);

    PersonOrchestrator orch;
    orch.configure(personProfile().orchestrator);
    orch.init(rt);
    if (!orch.open(opt, err)) {
        std::fprintf(stderr, "[person] init failed: %s\n", err.c_str());
        return 4;
    }
    orch.attachEgress(&layer);
    if (!dumpDir.empty()) orch.setDumpDir(dumpDir);

    layer.start();
    orch.start();

    std::printf("[person] nvr=%s interval=%dms channels=%zu report=%s%s\n",
                opt.nvrIp.c_str(), intervalMs, opt.channels.size(),
                opt.reportUrl.empty() ? "(none)" : opt.reportUrl.c_str(),
                dryRun ? " (dry-run)" : "");

    if (frames > 0) {
        // 联调路径：同步跑 N 轮（不经过队列，也不等周期），跑完把 egress 排干再退
        for (int i = 0; i < frames; ++i) {
            orch.runOnce();
            if (i + 1 < frames && intervalMs > 0)
                std::this_thread::sleep_for(std::chrono::milliseconds(intervalMs));
        }
        layer.stop();                       // egress 线程退出前会把邮箱排干，确保这一轮真的发出去
        const auto s = orch.stats();
        std::printf("[person] frames=%d: cycles=%lu captures=%lu captureFail=%lu "
                    "alarms=%lu sent=%lu drop=%lu egressDropped=%zu\n",
                    frames, s.cycles, s.captures, s.captureFail,
                    s.alarms, s.sent, s.drop, layer.egressDropped());
        orch.stop();
        return 0;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    // 周期 tick 由入口产生（框架没有定时器）：post 一次 = 一次任务（cmd/person-run）。
    // 队列深度 1 + DISCARD_OLDEST：跑着的时候排队中的旧拍会被新拍覆盖，只跑最新，不补跑。
    const std::chrono::milliseconds interval(intervalMs);
    for (;;) {
        if (gStop.load()) break;
        Message task;
        task.type = MsgType::COMMAND;
        task.payload.topic = PersonOrchestrator::kRunTopic;
        if (orch.post(task) != 0)
            std::fprintf(stderr, "[person] queue rejected (BLOCK 策略才会发生), 本拍未入队\n");
        const auto wake = std::chrono::steady_clock::now() + interval;
        while (!gStop.load() && std::chrono::steady_clock::now() < wake)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    orch.requestStop();
    orch.stop();
    layer.stop();
    const auto s = orch.stats();
    std::printf("[person] stopped: cycles=%lu captures=%lu captureFail=%lu "
                "alarms=%lu sent=%lu drop=%lu egressDropped=%zu\n",
                s.cycles, s.captures, s.captureFail, s.alarms, s.sent, s.drop,
                layer.egressDropped());
    return 0;
}
