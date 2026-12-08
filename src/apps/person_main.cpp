// person_main.cpp — 人员业务常驻入口
//
// 一条链路：每 interval 抓一轮 -> 双模型 -> 三类告警 -> cameraAlarm POST。
// 用法: iotbox_person_main <person.json> [--once] [--interval MS]
//   --once        只跑一轮（联调用，不常驻）
//   --interval MS 临时覆盖配置里的 interval_ms
#include "iotbox/core/json.h"
#include "iotbox/person/person_config.h"
#include "iotbox/person/person_worker.h"
#include "iotbox/presentation/presentation.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

using namespace iotbox;

namespace {
std::atomic<bool> gStop{false};
void onSignal(int) { gStop.store(true); }
} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <person.json> [--once] [--interval MS]\n", argv[0]);
        return 2;
    }
    const std::string cfgPath = argv[1];
    bool once = false;
    int intervalOverride = 0;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--once") once = true;
        else if (a == "--interval" && i + 1 < argc) intervalOverride = std::atoi(argv[++i]);
        else { std::fprintf(stderr, "[person] unknown arg: %s\n", a.c_str()); return 2; }
    }

    JsonPtr root;
    std::string err;
    if (!loadJsonFromFile(cfgPath, root, err)) {
        std::fprintf(stderr, "[person] %s\n", err.c_str());
        return 1;
    }

    PersonWorkerConfig wc;
    wc.nvrIp   = root->at("nvr_ip").asString("");
    wc.nvrUser = root->at("nvr_username").asString("admin");
    wc.nvrPass = root->at("nvr_password").asString("");
    wc.captureWidth  = static_cast<int>(root->at("capture_width").asInt(960));
    wc.captureHeight = static_cast<int>(root->at("capture_height").asInt(540));
    wc.intervalMs = intervalOverride > 0 ? intervalOverride
                                         : static_cast<int>(root->at("interval_ms").asInt(30000));
    wc.framePoolBytes = static_cast<std::size_t>(
                            root->at("frame_pool_bytes").asInt(512 * 1024));
    wc.reportUrl = root->at("report_url").asString("");
    wc.token     = root->at("token").asString("");
    wc.sip       = root->at("sip").asString("");

    if (wc.nvrIp.empty() || wc.nvrPass.empty()) {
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
        wc.channels.push_back(std::move(ch));
    }

    if (!parsePersonInspectorConfig(*root, wc.inspector, err)) {
        std::fprintf(stderr, "[person] %s\n", err.c_str());
        return 1;
    }

    CurlCliHttpClient http(15);
    PersonWorker worker;
    if (!worker.init(wc, wc.reportUrl.empty() ? nullptr : &http, err)) {
        std::fprintf(stderr, "[person] init failed: %s\n", err.c_str());
        return 4;
    }

    std::printf("[person] nvr=%s interval=%dms channels=%zu report=%s\n",
                wc.nvrIp.c_str(), wc.intervalMs, wc.channels.size(),
                wc.reportUrl.empty() ? "(none)" : wc.reportUrl.c_str());

    if (once) {
        worker.runOnce();
        const auto s = worker.stats();
        std::printf("[person] once: captures=%lu alarms=%lu posts=%lu postFail=%lu\n",
                    s.captures, s.alarms, s.posts, s.postFail);
        return 0;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    worker.start();
    while (!gStop.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    worker.stop();
    const auto s = worker.stats();
    std::printf("[person] stopped: cycles=%lu captures=%lu captureFail=%lu "
                "alarms=%lu posts=%lu postFail=%lu\n",
                s.cycles, s.captures, s.captureFail, s.alarms, s.posts, s.postFail);
    return 0;
}
