// person_worker.h — 人员业务常驻 Worker（调度 + 推理一个线程，上报一个线程）
//
// 刻意不套 InspectionOrchestrator：person 没有 route/预置位/点位/epoch，
// 一次"任务"就是一帧，所以这里只有两件事：
//   1) 每 interval 对每个通道抓一帧 -> 双模型推理 -> 生成 0~3 条告警 -> 投上报队列
//   2) 上报线程逐条 POST cameraAlarm，网络慢不阻塞下一轮采集
// 线程：worker 1 + egress 1；状态只有每通道计数，没有状态机。
#ifndef IOTBOX_PERSON_WORKER_H
#define IOTBOX_PERSON_WORKER_H

#include "iotbox/person/person_inspector.h"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace iotbox {

class IHttpClient;

struct PersonChannelCfg {
    int         channel = 1;             // NVR 本地通道号
    std::string businessChannel;         // 上报用的 camera_channel（3402000000132...）
};

struct PersonWorkerConfig {
    std::string nvrIp;
    std::string nvrUser = "admin";
    std::string nvrPass;
    int         captureWidth = 960;
    int         captureHeight = 540;
    int         intervalMs = 30000;
    std::size_t framePoolBytes = 512 * 1024;

    std::vector<PersonChannelCfg> channels;

    std::string reportUrl;               // cameraAlarm 接口
    std::string token;                   // 请求头 token
    std::string sip;                     // device_num

    PersonInspectorConfig inspector;
};

class PersonWorker {
public:
    struct Stats {
        unsigned long cycles = 0;        // 完成的轮次
        unsigned long captures = 0;      // 成功抓到的帧
        unsigned long captureFail = 0;
        unsigned long alarms = 0;        // 生成的告警条数
        unsigned long posts = 0;         // 上报成功
        unsigned long postFail = 0;
    };

    PersonWorker();
    ~PersonWorker();

    // 建 NVR + 加载模型；http 由调用方持有，可为空（空则只打日志不发送，便于联调）
    bool init(const PersonWorkerConfig& cfg, IHttpClient* http, std::string& err);

    void start();
    void stop();
    bool running() const;

    // 同步跑一轮（调试 / --once），不启线程
    void runOnce();

    Stats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace iotbox

#endif // IOTBOX_PERSON_WORKER_H
