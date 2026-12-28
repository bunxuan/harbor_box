// metrics.h — 轻量只读观测：队列/Unit 指标快照 + 装配根汇总
//
// 定位：只观察执行效果，不参与调度、不增减线程、不持有业务状态。
//   - QueueMetrics：由队列自身记录（当前/峰值/接受/拒绝/淘汰/取消/出队/排队等待）；
//   - UnitMetrics ：由单元基座在 handleNow 外层统一计时（处理次数/成功失败/总耗时/最大耗时）；
//   - IMetricsSource / MetricsCollector：装配根显式注册各单元，周期或收尾时拉取快照格式化输出。
//
// 时间统一用微秒累计，避免 Orchestrator/ReportUnit 等亚毫秒处理被毫秒取整成 0。
#ifndef IOTBOX_METRICS_H
#define IOTBOX_METRICS_H

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace iotbox {

// 队列观测快照（按元素条数；bytes* 仅 UploadWorker 这类按字节限额的队列使用）。
struct QueueMetrics {
    std::size_t capacity = 0;          // 条数上限
    std::size_t current = 0;           // 当前滞留条数
    std::size_t peak = 0;              // 历史峰值滞留条数
    std::size_t bytesCurrent = 0;      // 当前字节数（默认 0）
    std::size_t bytesCapacity = 0;     // 字节上限（默认 0）
    std::uint64_t accepted = 0;        // 成功入队条数
    std::uint64_t rejected = 0;        // 满/超预算拒绝入队条数
    std::uint64_t evicted = 0;         // DISCARD_OLDEST 淘汰旧元素条数
    std::uint64_t cancelled = 0;       // 停机时取消的未发条数（如 UploadWorker）
    std::uint64_t dequeued = 0;        // 成功出队条数（用于计算平均排队等待）
    std::uint64_t waitTotalUs = 0;     // 出队元素累计排队等待（微秒）
    std::uint64_t waitMaxUs = 0;       // 单条最大排队等待（微秒）
};

// 单个 Unit 的观测快照：队列指标 + handleNow 处理指标。
struct UnitMetrics {
    QueueMetrics queue;
    std::uint64_t processed = 0;       // 进入 handleNow 的次数
    std::uint64_t completed = 0;       // handleNow 正常返回次数
    std::uint64_t failed = 0;          // handleNow 抛出异常次数
    std::uint64_t totalProcessUs = 0;  // handleNow 累计处理耗时（微秒）
    std::uint64_t maxProcessUs = 0;    // 单次最大处理耗时（微秒）
};

struct NamedUnitMetrics {
    std::string name;
    UnitMetrics metrics;
};

class IMetricsSource {
public:
    virtual ~IMetricsSource() = default;
    virtual UnitMetrics metrics() const = 0;
};

// 单元处理计时累加器：调用方在 runLoop 中用 handleNow 前后时间记录；内部只做原子累加，无锁。
struct UnitRunStats {
    std::atomic<std::uint64_t> processed{0};
    std::atomic<std::uint64_t> completed{0};
    std::atomic<std::uint64_t> failed{0};
    std::atomic<std::uint64_t> totalProcessUs{0};
    std::atomic<std::uint64_t> maxProcessUs{0};

    void record(std::uint64_t elapsedUs, bool ok) {
        processed.fetch_add(1, std::memory_order_relaxed);
        if (ok) completed.fetch_add(1, std::memory_order_relaxed);
        else    failed.fetch_add(1, std::memory_order_relaxed);
        totalProcessUs.fetch_add(elapsedUs, std::memory_order_relaxed);
        std::uint64_t cur = maxProcessUs.load(std::memory_order_relaxed);
        while (cur < elapsedUs &&
               !maxProcessUs.compare_exchange_weak(cur, elapsedUs,
                                                   std::memory_order_relaxed)) {
        }
    }

    void fill(UnitMetrics& out) const {
        out.processed = processed.load(std::memory_order_relaxed);
        out.completed = completed.load(std::memory_order_relaxed);
        out.failed = failed.load(std::memory_order_relaxed);
        out.totalProcessUs = totalProcessUs.load(std::memory_order_relaxed);
        out.maxProcessUs = maxProcessUs.load(std::memory_order_relaxed);
    }
};

inline std::uint64_t elapsedUsSince(std::chrono::steady_clock::time_point start) {
    const auto d = std::chrono::steady_clock::now() - start;
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(d).count();
    return us > 0 ? static_cast<std::uint64_t>(us) : 0u;
}

// 装配根持有的聚合器：显式注册 IMetricsSource，按需拉取快照并格式化。
// 不启动线程、不持锁调用 source->metrics()，自身无业务状态。
class MetricsCollector {
public:
    void add(const std::string& name, const IMetricsSource* source) {
        if (name.empty() || !source) return;
        std::lock_guard<std::mutex> lk(mtx_);
        for (auto& e : entries_) {
            if (e.source == source) {
                e.name = name;
                return;
            }
        }
        entries_.push_back(Entry{name, source});
    }

    void clear() {
        std::lock_guard<std::mutex> lk(mtx_);
        entries_.clear();
    }

    std::vector<NamedUnitMetrics> snapshot() const {
        std::vector<Entry> entries;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            entries = entries_;
        }
        std::vector<NamedUnitMetrics> out;
        out.reserve(entries.size());
        for (const auto& e : entries) {
            if (e.source) out.push_back(NamedUnitMetrics{e.name, e.source->metrics()});
        }
        return out;
    }

    std::string format() const {
        std::string out = "========== HARBOR RUNTIME METRICS ==========\n";
        const auto rows = snapshot();
        char buf[512];
        for (const auto& row : rows) {
            const UnitMetrics& m = row.metrics;
            const QueueMetrics& q = m.queue;
            const double avgWaitMs = q.dequeued
                ? static_cast<double>(q.waitTotalUs) / static_cast<double>(q.dequeued) / 1000.0
                : 0.0;
            const std::uint64_t procCount = m.completed + m.failed;
            const double avgProcMs = procCount
                ? static_cast<double>(m.totalProcessUs) / static_cast<double>(procCount) / 1000.0
                : 0.0;

            char bytesBuf[72] = {0};
            if (q.bytesCapacity) {
                std::snprintf(bytesBuf, sizeof(bytesBuf), " bytes=%zu/%zu",
                              q.bytesCurrent, q.bytesCapacity);
            }
            const int n = std::snprintf(
                buf, sizeof(buf),
                "[%s]\n"
                "  Queue:   %zu/%zu (peak %zu%s)  Accepted: %llu  Rejected: %llu  Evicted: %llu  Cancelled: %llu\n"
                "  Wait:    avg %.2f ms  max %.2f ms  (dequeued %llu)\n"
                "  Process: avg %.2f ms  max %.2f ms  Processed: %llu  Completed: %llu  Failed: %llu\n",
                row.name.c_str(), q.current, q.capacity, q.peak, bytesBuf,
                static_cast<unsigned long long>(q.accepted),
                static_cast<unsigned long long>(q.rejected),
                static_cast<unsigned long long>(q.evicted),
                static_cast<unsigned long long>(q.cancelled),
                avgWaitMs, static_cast<double>(q.waitMaxUs) / 1000.0,
                static_cast<unsigned long long>(q.dequeued),
                avgProcMs, static_cast<double>(m.maxProcessUs) / 1000.0,
                static_cast<unsigned long long>(m.processed),
                static_cast<unsigned long long>(m.completed),
                static_cast<unsigned long long>(m.failed));
            if (n > 0) out.append(buf, static_cast<std::size_t>(n));
        }
        out += "=============================================\n";
        return out;
    }

private:
    struct Entry {
        std::string name;
        const IMetricsSource* source;
    };
    mutable std::mutex mtx_;
    std::vector<Entry> entries_;
};

} // namespace iotbox

#endif // IOTBOX_METRICS_H