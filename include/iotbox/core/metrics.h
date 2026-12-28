// metrics.h — 轻量只读观测：队列/Unit 指标快照 + 装配根汇总
//
// 定位：只观察执行效果，不参与调度、不增减线程、不持有业务状态。
//   - QueueMetrics：由队列自身记录（当前/峰值/接受/拒绝/淘汰/取消/出队/排队等待）；
//   - UnitMetrics ：由单元基座在 handleNow 外层统一计时（处理次数/成功失败/总耗时/最大耗时），
//                   并可选携带模块自打的内部 StageMetrics（第二步细分）；
//   - StageStats/StageTimer：固定槽位原子累加 + RAII 作用域计时，供各模块边界打点；
//   - IMetricsSource / MetricsCollector：装配根显式注册各单元，周期或收尾时拉取快照格式化输出。
//
// 时间统一用微秒累计，避免 Orchestrator/ReportUnit 等亚毫秒处理被毫秒取整成 0。
#ifndef IOTBOX_METRICS_H
#define IOTBOX_METRICS_H

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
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

// 单个 Unit 内部阶段的观测快照（第二步细分：如 capture 的 ptz/snapshot、infer 的 decode/meter）。
struct StageMetrics {
    std::string name;
    std::uint64_t count = 0;           // 进入该阶段的次数(重试/多次模型调用会累计)
    std::uint64_t totalUs = 0;         // 该阶段累计耗时（微秒）
    std::uint64_t maxUs = 0;           // 单次最大耗时（微秒）
};

// 单个 Unit 的观测快照：队列指标 + handleNow 处理指标 + 内部细分阶段。
struct UnitMetrics {
    QueueMetrics queue;
    std::uint64_t processed = 0;       // 进入 handleNow 的次数
    std::uint64_t completed = 0;       // handleNow 正常返回次数
    std::uint64_t failed = 0;          // handleNow 抛出异常次数
    std::uint64_t totalProcessUs = 0;  // handleNow 累计处理耗时（微秒）
    std::uint64_t maxProcessUs = 0;    // 单次最大处理耗时（微秒）
    std::vector<StageMetrics> stages;  // 可选内部阶段（按注册顺序；默认空）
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

// 内部阶段计时累加器：固定槽位(避免热路径分配)，由各模块在自己的边界打点。
//   define 只在构造期调用；record 可由多个工作线程并发调用(原子累加)。
class StageStats {
public:
    static constexpr std::size_t kMaxStages = 16;

    StageStats() = default;
    StageStats(std::initializer_list<const char*> names) { define(names); }
    StageStats(const StageStats&) = delete;
    StageStats& operator=(const StageStats&) = delete;

    void define(std::initializer_list<const char*> names) {
        n_ = 0;
        for (const char* name : names) {
            if (!name || n_ >= kMaxStages) break;
            names_[n_++] = name;
            slots_[n_ - 1].count.store(0, std::memory_order_relaxed);
            slots_[n_ - 1].totalUs.store(0, std::memory_order_relaxed);
            slots_[n_ - 1].maxUs.store(0, std::memory_order_relaxed);
        }
    }

    void record(std::size_t index, std::uint64_t elapsedUs) {
        if (index >= n_) return;
        Slot& s = slots_[index];
        s.count.fetch_add(1, std::memory_order_relaxed);
        s.totalUs.fetch_add(elapsedUs, std::memory_order_relaxed);
        std::uint64_t cur = s.maxUs.load(std::memory_order_relaxed);
        while (cur < elapsedUs &&
               !s.maxUs.compare_exchange_weak(cur, elapsedUs,
                                              std::memory_order_relaxed)) {
        }
    }

    void fill(std::vector<StageMetrics>& out) const {
        for (std::size_t i = 0; i < n_; ++i) {
            StageMetrics m;
            m.name = names_[i] ? names_[i] : "";
            m.count = slots_[i].count.load(std::memory_order_relaxed);
            m.totalUs = slots_[i].totalUs.load(std::memory_order_relaxed);
            m.maxUs = slots_[i].maxUs.load(std::memory_order_relaxed);
            out.push_back(std::move(m));
        }
    }

    std::size_t size() const { return n_; }

private:
    struct Slot {
        std::atomic<std::uint64_t> count{0};
        std::atomic<std::uint64_t> totalUs{0};
        std::atomic<std::uint64_t> maxUs{0};
    };
    std::array<Slot, kMaxStages> slots_{};
    std::array<const char*, kMaxStages> names_{};
    std::size_t n_ = 0;
};

// RAII 阶段计时：作用域退出时自动把耗时计入对应槽位(含提前 return/异常路径)。
class StageTimer {
public:
    StageTimer(StageStats& stats, std::size_t index)
        : stats_(&stats), index_(index), start_(std::chrono::steady_clock::now()) {}
    ~StageTimer() {
        if (stats_) stats_->record(index_, elapsedUsSince(start_));
    }
    StageTimer(const StageTimer&) = delete;
    StageTimer& operator=(const StageTimer&) = delete;

private:
    StageStats* stats_;
    std::size_t index_;
    std::chrono::steady_clock::time_point start_;
};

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

            if (!m.stages.empty()) {
                out += "  Stages:\n";
                char sbuf[160];
                for (const auto& s : m.stages) {
                    const double avgMs = s.count
                        ? static_cast<double>(s.totalUs) / static_cast<double>(s.count) / 1000.0
                        : 0.0;
                    const int sn = std::snprintf(
                        sbuf, sizeof(sbuf),
                        "    %-12s avg %.2f ms  max %.2f ms  n=%llu\n",
                        s.name.c_str(), avgMs, static_cast<double>(s.maxUs) / 1000.0,
                        static_cast<unsigned long long>(s.count));
                    if (sn > 0) out.append(sbuf, static_cast<std::size_t>(sn));
                }
            }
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