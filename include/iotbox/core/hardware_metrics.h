// hardware_metrics.h — 进程内硬件负载观测（第三步）
//
// 只做只读采样与格式化：不参与调度、不增减线程、不改变业务拓扑。
//   - CPU：进程 CPU 占用率（100% = 单核满载，可超过 100%）+ 累计 CPU 时间；
//          Linux 额外给出 top N 线程 CPU 占用率（/proc/self/task/<tid>/stat）；
//          Windows 仅进程级（GetProcessTimes），线程列表为空。
//   - NPU：RK3588 的负载文件是板端/内核相关接口，采用“候选路径 + 环境变量覆盖”的
//          尽力而为读取；读不到或格式不认识时明确标记 unavailable，不影响业务流程。
//          可用 IOTBOX_NPU_LOAD_PATH=/path/to/load 指定实际板端路径。
#ifndef IOTBOX_CORE_HARDWARE_METRICS_H
#define IOTBOX_CORE_HARDWARE_METRICS_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace iotbox {

struct CpuThreadMetrics {
    int tid = 0;
    std::string name;              // Linux /proc/<tid>/comm；Windows 暂不采集线程
    double cpuPercent = 0.0;       // 采样窗口内该线程占用（100% = 单核）
};

struct HardwareMetrics {
    bool cpuAvailable = false;
    double processCpuPercent = 0.0;     // 本次采样窗口内的进程 CPU 占用（100% = 单核）
    double sampleWindowSec = 0.0;       // 距上次采样的实际时间窗口（秒）
    std::uint64_t processCpuTimeMs = 0; // 进程累计 CPU 时间（毫秒）
    std::vector<CpuThreadMetrics> threads; // top N 线程，按 cpuPercent 降序
    std::string cpuError;               // cpuAvailable=false 时的原因

    bool npuAvailable = false;
    double npuLoadPercent = 0.0;        // 0..100；多核报告取平均
    std::string npuSource;              // 成功读取的文件路径
    std::string npuError;               // npuAvailable=false 时的尝试记录/原因
};

// 解析 /proc/<pid>/stat（或 /proc/self/task/<tid>/stat）中的 utime+stime（单位 clock ticks）。
// 兼容 comm 中含空格/括号：以最后一个 ')' 作为字段起点。纯函数，便于在非 Linux 上单测。
bool parseProcStatCpuTicks(const std::string& statLine, std::uint64_t& ticks);

// 解析 NPU 负载文本：
//   1) 含 '%' 的文本（如 debugfs "NPU load: Core0: 0%, Core1: 12%, Core2: 24%"）取所有百分数平均；
//   2) 纯数值/数值@频率（如 "12@1000000000Hz"、"45"），值需在 0..100。
// 返回 false 表示无法识别。
bool parseNpuLoadText(const std::string& text, double& percent);

// 进程内硬件采样器：构造时记录 CPU 基线，每次 sample() 计算相对上一次采样的窗口均值。
// 默认 NPU 路径：优先环境变量 IOTBOX_NPU_LOAD_PATH，否则 Linux 下尝试
//   /sys/kernel/debug/rknpu/load、/sys/class/devfreq/fdab0000.npu/load。
// 也可在构造时显式传入路径（单元测试/特殊板卡）。
class HardwareSampler {
public:
    explicit HardwareSampler(std::vector<std::string> npuLoadPaths = {},
                             std::size_t maxThreads = 5);
    ~HardwareSampler();
    HardwareSampler(const HardwareSampler&) = delete;
    HardwareSampler& operator=(const HardwareSampler&) = delete;

    HardwareMetrics sample();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 格式化 [Hardware] 区块（含首尾分隔线，可直接拼接到运行指标输出后）。
std::string formatHardwareMetrics(const HardwareMetrics& m);

} // namespace iotbox

#endif // IOTBOX_CORE_HARDWARE_METRICS_H