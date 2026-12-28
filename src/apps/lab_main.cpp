// lab_main.cpp — 实验室单通道真机入口
//
// 用法(在 harbor_box 根目录，或传全路径):
//   iotbox_lab <config.json> <task.json> [--synthetic] [--rknn] [--channel N]
//
// 与 iotbox_inspect 共用同一套 AppConfig 与装配(inspection_assembly)：
// config.json 是唯一入口，同目录装载 camera/model/calibration/standard。
// 区别只有三点：只装一个通道；报告只打印不 POST；默认 Mock，--rknn 切真 RKNN。
//
// --synthetic  不接 NVR，用合成帧跑链路(只能配 Mock，合成帧不是 JPEG/BGR)
// --rknn       真实 RKNN 推理；未用 OpenCV+RKNN 构建时直接报错退出，不静默退回 Mock
// --channel N  指定本地通道号
#include "inspection_assembly.h"

#include "iotbox/core/json.h"
#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"
#include "iotbox/presentation/yongyao_codec.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace iotbox;

namespace {

std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        logx::warn("", "[lab] cannot open %s", path.c_str());
        return {};
    }
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        logx::warn("", "usage: %s <config.json> <task.json> "
                       "[--synthetic] [--rknn] [--channel N]", argv[0]);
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
            logx::warn("", "[lab] unknown arg: %s", a.c_str());
            return 2;
        }
    }
    if (synthetic && wantRknn) {
        logx::warn("", "[lab] --synthetic 和 --rknn 不能同时用：合成帧不是 JPEG/BGR，喂不了 RKNN");
        return 2;
    }

    // —— 装配：配置/NVR/Runtime/Orchestrator/Inspector/采图/推理 ——
    apps::AssemblyOptions opt;
    opt.configPath        = configPath;
    opt.synthetic         = synthetic;
    opt.wantRknn          = wantRknn;
    opt.wantMock          = !wantRknn;
    opt.onlyChannel       = forcedChannel;
    opt.autoSingleChannel = (forcedChannel <= 0);
    opt.deviceName        = "lab-nvr";
    opt.reportToken       = "lab";

    apps::InspectionAssembly a;
    std::string err;
    if (!a.build(opt, err)) {
        logx::warn("", "[lab] %s", err.c_str());
        return 1;
    }
    logx::info("", "[lab] config=%s channel=%d mode=%s",
               configPath.c_str(), a.channel, a.cfg.synthetic ? "synthetic" : "nvr");

    // 报告只打印；报告出口是入口自己的事，不进装配
    a.bus.subscribe(topics::kCmdInspection, [&a](const Message& m) { a.orch.submit(m); });
    a.bus.subscribe(topics::kCmdSnapshot,   [&a](const Message& m) { a.orch.submit(m); });   // 图片采集任务
    a.bus.subscribe(topics::kCmdInspectionStop, [&a](const Message&) { a.orch.requestStop(); });
    a.bus.subscribe(topics::kEvtInspectionReport, [](const Message& m) {
        logx::info("lab report", "%s", m.payload.json ? m.payload.json->dump().c_str() : "{}");
    });

    for (auto& c : a.caps) c->start();
    a.inf->start();
    a.uploadWorker.start();
    a.reportUnit.start();
    a.orch.start();

    // —— 任务：永耀原始 payload -> YongYaoCodec（新协议） ——
    const std::string taskText = readFile(taskPath);
    if (taskText.empty()) {
        logx::warn("", "[lab] bad task: %s", taskPath.c_str());
        return 4;
    }
    ByteBuffer raw;
    raw.data.assign(taskText.begin(), taskText.end());
    YongYaoCodec codec;
    codec.feed(raw);
    Message cmd;
    if (!codec.decode(cmd)) {
        logx::warn("", "[lab] task decode failed");
        return 5;
    }

    // 等待上限估算：单预置位 ≈ dwellMs(云台驻留) + 5s(goto/抓图/最多3次重抓/推理/判定)，
    // 整单再加 10s 固定余量（拆 Route、首条入队、egress 排干）。
    // 封顶 290s：lab 是单通道调试入口，任务通常 5~10 个物理位(75~150s)；
    //   超过 19 个位(≈295s)说明任务或云台异常，再等只会拖住调试。
    static constexpr int kPerPresetOverheadMs = 5000;
    static constexpr int kBatchFixedMs        = 10000;
    static constexpr int kWaitCapMs           = 290000;
    static constexpr int kWaitEmptyMs         = 30000;   // 任务里没 presets 时兜底

    int expected = 0;
    if (cmd.payload.json) {
        Json& tasks = (*cmd.payload.json)["tasks"];
        for (std::size_t i = 0; i < tasks.size(); ++i) {
            expected += static_cast<int>(tasks[i]["presets"].size());
            // 归一结果的现场速查：一条 task 一行，v2 才会带 algos
            logx::info("lab", "task %s ch=%s algo=%s presets=%d",
                       tasks[i]["taskName"].dump().c_str(),
                       tasks[i]["cameraChannel"].dump().c_str(),
                       tasks[i].has("algos") ? tasks[i]["algos"].dump().c_str() : "-",
                       static_cast<int>(tasks[i]["presets"].size()));
        }
    }
    const int waitMs = std::min(
        expected > 0 ? expected * (a.hik.dwellMs + kPerPresetOverheadMs) + kBatchFixedMs
                     : kWaitEmptyMs,
        kWaitCapMs);
    a.bus.publish(cmd);

    logx::info("", "[lab] task sent: %s, %d point(s), wait up to %ds...",
               taskPath.c_str(), expected, waitMs / 1000);
    for (int i = 0; i < waitMs / 100; ++i) {
        if (a.orch.phase() == InspPhase::DONE) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (a.orch.phase() != InspPhase::DONE)
        logx::info("", "[lab] wait timeout, command may still be running");

    logx::info("", "[lab] phase=%d processed=%zu reportsAccepted=%zu reportsGenerated=%zu aborted=%zu",
               static_cast<int>(a.orch.phase()), a.orch.processedCount(),
               a.orch.reportCount(), a.reportUnit.reportsGenerated(), a.orch.abortedCount());

    if (a.orch.phase() == InspPhase::DONE) {
        a.reportUnit.waitIdle(5000);
        a.uploadWorker.waitIdle(5000);
    }
    a.orch.requestStop();
    for (auto& c : a.caps) c->stop();
    a.inf->stop();
    a.orch.stop();
    a.reportUnit.stop();
    a.uploadWorker.stop();
    a.logMetrics("metrics");
    if (a.cam) a.cam->close();
    // 成功判据: 出过报告(巡检) 或 至少完成一个点(图片采集没有报告, reports 恒为 0)
    return (a.orch.reportCount() > 0 || a.orch.processedCount() > 0) ? 0 : 7;
}
