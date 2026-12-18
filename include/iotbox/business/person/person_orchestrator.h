// person_orchestrator.h — 人员业务编排者（与巡检 Orchestrator 同构的最小版）
//
// 和 InspectionOrchestrator 一样继承 WorkerUnitBase：1 条输入队列 + profile 给定的常驻线程 +
// waitPop -> handleNow，自己不起线程、不写 sleep 循环、不自己建上报线程。
// 区别只在载荷：巡检 handleNow 收 cmd/inspection 派 route；person 收 cmd/person-run 跑一次任务。
//
// 周期 tick 由入口产生（框架里没有周期定时器，巡检的 cmd 也是外部 post 的）：
//   入口 while(!stop) { post(tick); sleep_until(next); }
//   队列配 maxBlocks=1 + DISCARD_OLDEST —— 排队中的旧拍会被新拍覆盖（不补跑），
//   等价于原来 workerLoop 的 "next < now 就 next = now"，不会补跑，且只跑最新一拍。
//
// 上报不再自己起 egress 线程：组好 cameraAlarm JSON 后交给 core 的 IReportEgress
// （装配期注入 presentation 的 egress 邮箱），由 T-Egress 线程 POST，白拿邮箱背压/失败日志/dry-run。
#ifndef IOTBOX_PERSON_ORCHESTRATOR_H
#define IOTBOX_PERSON_ORCHESTRATOR_H

#include "iotbox/core/egress.h"      // IReportEgress
#include "iotbox/core/runtime.h"
#include "iotbox/business/person/person_inspector.h"

#include <opencv2/core.hpp>   // sendAlarms 的签名用到 cv::Mat

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace iotbox {

class NvrDevice;
class CurlCliNvrHttpClient;

struct PersonChannelCfg {
    int         channel = 1;             // NVR 本地通道号
    std::string businessChannel;         // 上报用的 camera_channel（3402000000132...）
    // 这个通道跑哪些模型，引用 models[].name；空 = 全部（老配置不写即维持原行为）。
    // 写错名字在 open() 阶段就报错退出，不会静默少跑一个模型。
    std::vector<std::string> models;
};

struct PersonOptions {
    std::string nvrIp;
    std::string nvrUser = "admin";
    std::string nvrPass;
    int         captureWidth  = 960;
    int         captureHeight = 540;
    std::size_t framePoolBytes = 512 * 1024;   // 单帧块大小；NVR 池按 4 块

    std::vector<PersonChannelCfg> channels;

    std::string reportUrl;               // cameraAlarm 接口
    std::string token;                   // 请求头 token
    std::string sip;                     // device_num

    PersonInspectorConfig inspector;
};

// 一条待上报的告警：文案 + 该条要画框的检测（全框/head/fall 三类规则各一条）
struct PersonAlarm {
    const char*                  msg   = "";
    std::vector<PersonDetection> boxes;
};

class PersonOrchestrator final : public WorkerUnitBase {
public:
    static constexpr UnitId      kUnitId    = 120;
    // 入口主题: topics::kCmdPersonRun ("cmd/person-run")，一次任务 = 一次 tick。
    // 不在类内再定义一份，避免同一个字符串两处真相。

    struct Stats {
        unsigned long cycles = 0;        // 完成的轮次
        unsigned long captures = 0;      // 成功抓到的帧
        unsigned long captureFail = 0;
        unsigned long alarms = 0;        // 生成的告警条数
        unsigned long sent = 0;          // 交给 egress 队列的条数（实际 HTTP 结果看 L1 日志）
        unsigned long drop = 0;          // 无出口/直连失败的条数
    };

    PersonOrchestrator();
    ~PersonOrchestrator() override;                          // unique_ptr 成员的析构放在 cpp

    UnitId id() const override { return kUnitId; }
    void   handleNow(Task& t) override;   // 只认 cmd/person-run（一次任务）

    // 装配期: 建 NVR + 加载模型（不叫 init，避免隐藏 IWorkerUnit::init(RuntimeManager&)）
    bool open(const PersonOptions& o, std::string& err);

    void attachEgress(IReportEgress* egress) { egress_ = egress; }     // 首选出口(只入队)
    void attachHttp(IHttpClient* http) { http_ = http; }               // 没挂 layer 时兜底直连
    void setDumpDir(const std::string& d) { dumpDir_ = d; }            // 非空则每轮把带框帧落盘(联调)
    void requestStop() { stopReq_.store(true); }                       // 让在跑的 cycle 尽快退

    void runOnce();                        // 调试 / --once：同步跑一轮，不经过队列
    Stats stats() const;

private:
    void cycle();
    void sendAlarms(const PersonChannelCfg& ch, const cv::Mat& bgr,
                    const std::vector<PersonAlarm>& list);    // 画框编码 + 组 JSON + 上报
    void report(Json& req, const std::string& alarm, int channel);
    bool halted() const { return stopReq_.load(); }

    PersonOptions opt_;
    // 与 opt_.channels 同序的模型下标表；某一项为空 = 该通道跑全部模型。
    // 名字 -> 下标在 open() 里解析一次，cycle() 里不再比字符串。
    std::vector<std::vector<std::size_t>> chModels_;
    std::unique_ptr<CurlCliNvrHttpClient> nvrHttp_;
    std::unique_ptr<NvrDevice>            dev_;
    PersonInspector                       inspector_;

    IReportEgress*     egress_ = nullptr;
    IHttpClient*       http_   = nullptr;
    std::string        dumpDir_;             // 空 = 不落图(联调时把每轮带框帧存成 jpg)

    std::atomic<bool> stopReq_{false};
    std::atomic<unsigned long> cycles_{0}, captures_{0}, captureFail_{0},
                               alarms_{0}, sent_{0}, drop_{0};
};

} // namespace iotbox

#endif // IOTBOX_PERSON_ORCHESTRATOR_H
