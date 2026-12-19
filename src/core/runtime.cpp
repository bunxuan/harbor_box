// runtime.cpp — WorkerUnitBase 的实现(队列接入 + 固定线程的启动/停止)
#include "iotbox/core/runtime.h"

namespace iotbox {

void WorkerUnitBase::init(RuntimeManager& rt) {
    // 输入队列一律按画像建 BoundedQueue: 一个单元可能有多个上游单元向它 post(cmd + 事件 + 停止信号)。
    //   秒级速率下 mutex 竞争测不出来, 不为此再维护一套无锁实现。
    input_ = rt.createQueue<Task>(profile_.queue);
    threads_ = profile_.thread.initThreads ? profile_.thread.initThreads : 1u;
}

int WorkerUnitBase::post(const Task& t) {
    if (!input_) return -1;
    Task copy = t;                         // 入队前拷一份: 队列独占所有权, 避免跨线程别名
    return input_->tryPush(std::move(copy)) ? 0 : -1;  // -1 表示满且策略拒绝入队(背压)
}

int WorkerUnitBase::start() {
    std::lock_guard<std::mutex> g(poolMtx_);
    if (!pool_.empty()) return static_cast<int>(pool_.size());   // 幂等: 重复 start 不重复起线程
    running_.store(true);
    for (std::uint32_t i = 0; i < threads_; ++i)
        pool_.emplace_back(&WorkerUnitBase::runLoop, this);
    return static_cast<int>(threads_);
}

void WorkerUnitBase::stop() {
    running_.store(false);
    // 线程最多在一个 waitPop 超时(50ms)后看到标志并退出；这里统一 join。
    std::lock_guard<std::mutex> g(poolMtx_);
    for (auto& th : pool_) if (th.joinable()) th.join();
    pool_.clear();
}

void WorkerUnitBase::runLoop() {
    Task t;
    while (running_.load(std::memory_order_relaxed)) {
        if (input_ && input_->waitPop(t, 50))
            handleNow(t);                              // 真正业务在子类
    }
}

} // namespace iotbox
