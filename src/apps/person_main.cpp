// person_main.cpp — 人员业务入口
//
// 一条链路：一拍 tick -> PersonOrchestrator 抓一轮 -> 双模型 -> 三类告警
//           -> 组 cameraAlarm JSON -> L1 egress 线程 POST。
//
// 用法: iotbox_person_main [options] <person.json>
//   位置参数: <person.json> 必须给，且允许出现在任意位置
//            (第一个不以 - 开头的参数即配置文件，第二个位置参数报错)。
//   --once      只跑一轮后退出，等价 --frames 1
//   --frames N  跑 N 轮后退出，轮间按配置的 interval_ms 等
//   --dump-dir  每轮把带框帧落成 jpg（现场排障用，生产不传）
//   --dry-run   上报换 RecordingHttpClient，不真 POST（首次接线防误发）
//   -h, --help  打印用法
//
// 文件结构（一个匿名 namespace + main 收尾，与其他 *_main 同构）:
//   namespace { 退出信号 / 资源画像 / 命令行 / 两条驱动路径 }
//   main()      —— 装配 + 分派
#include "iotbox/core/json.h"
#include "iotbox/core/hardware_metrics.h"
#include "iotbox/core/runtime.h"
#include "iotbox/core/topics.h"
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
// ==================================================================
//  退出信号
// ==================================================================
std::atomic<bool> gStop{false};
void onSignal(int) { gStop.store(true); }

// ==================================================================
//  资源画像
// ==================================================================
// person 只有"周期一拍 + 一个出口"，不复用巡检的整张画像，只给 Orchestrator 档
// 一条深度为 1 的队列：上一拍还在跑时这一拍直接丢（等于旧 loop 的 next = now，不补跑）。
ResourceProfileSet personProfile() {
    ResourceProfileSet ps;
    ps.platform = PlatformId::GENERIC;
    UnitProfile up;
    up.kind = UnitKind::ORCHESTRATOR;
    up.queue.capacity = 1;
    up.queue.drop     = DropPolicy::DISCARD_OLDEST;
    up.thread.initThreads = 1;
    ps.orchestrator = up;
    return ps;
}

// ==================================================================
//  命令行
// ==================================================================
// 运行模式(--once/--frames/--dump-dir/--dry-run)是"这一次怎么跑"，属 per-invocation，
// 故意留在 argv 而非 json: 写进配置文件就会有人忘了改回来
// （dryRun 忘关 -> 上报只记录不发送且返回 200，静默失效；
//   dumpDir 忘清 -> 每拍往 eMMC 写 jpg，一个月几十 GB）。
struct CliOptions {
    std::string cfgPath;
    bool        dryRun = false;   // 上报只记录不发送
    int         frames = 0;       // >0: 同步跑 N 轮后退出; 0: 常驻
    std::string dumpDir;          // 非空: 每轮落 jpg
};

enum class ParseStatus { kOk, kHelp, kError };

void printUsage(const char* prog) {
    std::printf(
        "usage: %s [options] <person.json>\n"
        "\n"
        "  <person.json>   人员业务配置（位置参数，可出现在任意位置）\n"
        "  --once          只跑一轮后退出，等价 --frames 1\n"
        "  --frames N      跑 N 轮后退出，轮间按配置的 interval_ms 等\n"
        "  --dump-dir DIR  每轮把带框帧落成 jpg（现场排障用，生产不传）\n"
        "  --dry-run       上报只记录不发送（首次接线防误发）\n"
        "  -h, --help      打印本用法\n", prog);
}

// 位置参数允许出现在任意位置: 第一个非 - 开头的是配置, 第二个直接报错。
// 这样 `--once x.json` 和 `x.json --once` 都成立，不用记顺序。
// 出口的 frames 已经是最终值: --frames 原值 / --once 折算成 1 / 两者都没 0(常驻)。
ParseStatus parseArgs(int argc, char** argv, CliOptions& out, std::string& err) {
    bool once      = false;
    bool framesSet = false;
    int  frames    = 0;

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--help" || a == "-h") return ParseStatus::kHelp;
        else if (a == "--once") once = true;
        else if (a == "--dry-run") out.dryRun = true;
        else if (a == "--frames") {
            // 后面没东西先兜一层；若跟的是别的 flag（"--frames --once"），atoi 得 0，
            // 由下面的"正整数"校验拦住，不会被静默吃掉。
            if (i + 1 >= argc) { err = "--frames 缺参数"; return ParseStatus::kError; }
            frames = std::atoi(argv[++i]);
            framesSet = true;
        }
        else if (a == "--dump-dir") {
            if (i + 1 >= argc) { err = "--dump-dir 缺参数"; return ParseStatus::kError; }
            out.dumpDir = argv[++i];
        }
        else if (!a.empty() && a[0] != '-') {
            if (out.cfgPath.empty()) out.cfgPath = a;
            else { err = "多余的位置参数: " + a; return ParseStatus::kError; }
        }
        else { err = "unknown arg: " + a; return ParseStatus::kError; }
    }

    if (out.cfgPath.empty()) {
        err = "缺少 <person.json>";
        return ParseStatus::kError;
    }
    // 只接受正整数: --frames 0 / --frames abc 一律算错，不静默转常驻
    if (framesSet && frames <= 0) {
        err = "--frames 需要正整数";
        return ParseStatus::kError;
    }
    if (once && !framesSet) { frames = 1; framesSet = true; }
    out.frames = framesSet ? frames : 0;
    return ParseStatus::kOk;
}

// ==================================================================
//  两条驱动路径
// ==================================================================
// —— 联调/CI 路径: 主线程同步跑 N 轮，跑完把 egress 排干再退 ——
//    走 runOnce() 而不是队列: 每一步都能确定地等它跑完，收口时 sent/drop 才可信。
int runNCycles(PersonOrchestrator& orch, PresentationLayer& layer, int frames) {
    for (int i = 0; i < frames; ++i) {
        if (gStop.load()) break;        // Ctrl-C 在轮间生效；当前轮由 cycle 自己跑完
        orch.runOnce();
    }
    layer.stop();                       // 退出前把邮箱同步排干，最后几条告警不会丢
    const auto s = orch.stats();
    std::printf("[person] frames=%d: cycles=%lu captures=%lu captureFail=%lu "
                "alarms=%lu sent=%lu drop=%lu egressDropped=%zu\n",
                frames, s.cycles, s.captures, s.captureFail,
                s.alarms, s.sent, s.drop, layer.egressDropped());
    orch.stop();
    return 0;
}

// —— 生产路径: 主线程只当定时器 ——
//    框架没有周期定时器，所以"每 interval 一拍"由这里产生；cycle 在 worker 线程跑。
//    队列深度 1 + DISCARD_OLDEST: 上一拍没跑完时这一拍直接顶掉旧的，不补跑。
int runForever(PersonOrchestrator& orch, PresentationLayer& layer, int intervalMs) {
    const std::chrono::milliseconds interval(intervalMs);
    while (!gStop.load()) {
        Message task;
        task.type = MsgType::COMMAND;
        task.payload.topic = topics::kCmdPersonRun;
        if (orch.post(task) != 0)
            std::fprintf(stderr, "[person] post failed (input queue unavailable), 本拍未入队\n");
        // 分片 sleep: 让 Ctrl-C 在 100ms 内被看见，而不是等这一拍睡满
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

} // namespace

// ==================================================================
//  入口: 只做装配与分派
// ==================================================================
int main(int argc, char** argv) {
    CliOptions cli;
    std::string argErr;
    const ParseStatus ps = parseArgs(argc, argv, cli, argErr);
    if (ps == ParseStatus::kHelp) {
        printUsage(argv[0]);
        return 0;
    }
    if (ps == ParseStatus::kError) {
        std::fprintf(stderr, "[person] %s\n", argErr.c_str());
        std::fprintf(stderr, "试试 %s --help\n", argv[0]);
        return 2;
    }

    // 信号要在起线程之前装好: 两条驱动路径都靠 gStop 退出。
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    JsonPtr root;
    std::string err;
    if (!loadJsonFromFile(cli.cfgPath, root, err)) {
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

    const int intervalMs = static_cast<int>(root->at("interval_ms").asInt(30000));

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
        // 这个通道跑哪些模型，引用 models[].name；不写 = 全部（老配置行为不变）
        // 先 has 再 operator[]：非 const operator[] 会把缺失键升格成 null，这里不能让它发生
        if (c.has("models")) {
            Json& ms = c["models"];
            if (!ms.isArray() || ms.size() == 0) {
                std::fprintf(stderr, "[person] channels[%zu].models 需要非空数组；"
                                     "要跑全部请删掉该字段\n", i);
                return 1;
            }
            for (std::size_t k = 0; k < ms.size(); ++k) {
                const std::string name = ms[k].asString("");
                if (name.empty()) {
                    std::fprintf(stderr, "[person] channels[%zu].models[%zu] 不是字符串\n",
                                 i, k);
                    return 1;
                }
                ch.models.push_back(name);
            }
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
    IHttpClient* http = cli.dryRun ? static_cast<IHttpClient*>(&recordingHttp) : &curlHttp;
    layer.setHttpClient(http);

    PersonOrchestrator orch;
    orch.configure(personProfile().orchestrator);
    orch.init(rt);
    if (!orch.open(opt, err)) {
        std::fprintf(stderr, "[person] init failed: %s\n", err.c_str());
        return 4;
    }
    orch.attachEgress(&layer);
    if (!cli.dumpDir.empty()) orch.setDumpDir(cli.dumpDir);

    layer.start();
    orch.start();
    HardwareSampler hwSampler;   // 进程内 CPU/NPU 只读基线；退出时输出最终汇总

    std::printf("[person] nvr=%s interval=%dms channels=%zu report=%s%s\n",
                opt.nvrIp.c_str(), intervalMs, opt.channels.size(),
                opt.reportUrl.empty() ? "(none)" : opt.reportUrl.c_str(),
                cli.dryRun ? " (dry-run)" : "");

    const int rc = cli.frames > 0 ? runNCycles(orch, layer, cli.frames)
                                  : runForever(orch, layer, intervalMs);
    std::printf("%s", formatHardwareMetrics(hwSampler.sample()).c_str());
    return rc;
}
