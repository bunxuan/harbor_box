// queues.h — 并发底座：统一队列契约 IQueue + 有界双端队列实现(BoundedQueue)
//
// 只保留一种实现：mutex + condvar + std::deque<T>，可安全 MPMC。
//   为什么不再手写块数组：本链速率是"秒级几次", 真正需要的是任务按预期交付、
//   队列有界、丢弃时资源正确归还；块分配/回收/游标维护换不回实际收益。
//   底层 deque 仍按块分配节点，具体分配/回收策略交给标准库维护。
//
// 硬规约在本文件的体现：
//   #1 队列不搬大对象     —— 这里只搬 FrameHandle/Task 等小值，大帧在 L3 帧池；
//   #4 水位替代无限增长   —— capacity_ 按元素条数封顶，watermark() 返回当前条数；
//   #5 背压策略显式枚举   —— DropPolicy 由构造传入，不写死。
//
// 投递失败的所有权约定：
//   tryPush() 返回 false 表示元素未入队，调用方仍拥有该元素（含其 FrameHandle 等资源），
//   队列不会对新元素调用 discard hook；只有 DISCARD_OLDEST 淘汰队列中已存在的旧元素时，
//   队列才在锁外调用 hook 回收旧元素。
#ifndef IOTBOX_QUEUES_H
#define IOTBOX_QUEUES_H

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

#include "iotbox/core/common.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  统一队列契约：非阻塞推 / 带超时弹 / 水位 / 丢弃回收钩子。
// ————————————————————————————————————————————————
template <class T>
class IQueue {
public:
    virtual ~IQueue() = default;
    virtual bool        tryPush(T&& v)                  = 0;  // 满时按 DropPolicy 处理；false=未入队
    virtual bool        waitPop(T& out, int timeoutMs)  = 0;  // 空则最多等 timeoutMs；超时返回 false
    virtual std::size_t watermark() const               = 0;  // 当前滞留元素数，供动态调参/告警
    // S-2: 资源回收钩子。队列在 DISCARD_OLDEST 背压下淘汰旧元素时, 用它归还旧元素隐含持有的资源(如帧槽)。
    //   REJECT / DISCARD_NEWEST 不会触发本钩子；若新元素被拒, 调用方按 false 自行回收。
    virtual void        setDiscardHook(std::function<void(T&)>) {}
};

// 队列句柄：统一以接口指针(shared_ptr)持有，生产/消费两侧共享同一个队列对象。
template <class T>
using QueueHandle = std::shared_ptr<IQueue<T>>;

// ============================================================
//  有界队列(BoundedQueue)
//  结构 = std::deque<T> 保存 FIFO 元素；容量以"条数"精确封顶。
//  正确性优先：mutex+condvar，可安全 MPMC。
// ============================================================
template <class T>
class BoundedQueue final : public IQueue<T> {
public:
    // capacity: 最多滞留元素条数（<=0 按 1 处理，保证有界）；drop: 满时背压策略。
    explicit BoundedQueue(std::size_t capacity = 64,
                          DropPolicy drop = DropPolicy::REJECT)
        : capacity_(capacity ? capacity : 1u), drop_(drop) {}

    // S-2: 注册"被丢弃元素回收回调"。
    //   约定: 在启动消费者线程之前设置, 运行期只读, 故不加锁。
    //   回调在释放队列锁之后执行, 允许访问其他锁(如 FrameBlockPool)。
    void setDiscardHook(std::function<void(T&)> f) override { onDiscard_ = std::move(f); }

    bool tryPush(T&& v) override {
        std::optional<T> victim;
        {
            std::lock_guard<std::mutex> g(m_);
            if (q_.size() >= capacity_) {
                if (drop_ == DropPolicy::REJECT) {
                    return false;                              // 新元素未入队，所有权归调用方
                } else if (drop_ == DropPolicy::DISCARD_OLDEST) {
                    victim.emplace(std::move(q_.front()));     // 淘汰最旧的已入队元素
                    q_.pop_front();
                } else {                                       // DISCARD_NEWEST
                    return false;                              // 新元素未入队，所有权归调用方
                }
            }
            q_.emplace_back(std::move(v));
        }
        cv_.notify_one();                                      // 唤醒一个等待的消费者
        if (victim && onDiscard_) onDiscard_(*victim);         // 锁外回收，避免锁顺序问题
        return true;
    }

    bool waitPop(T& out, int timeoutMs) override {
        std::unique_lock<std::mutex> lk(m_);
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                          [&] { return !q_.empty(); })) {     // 谓词防虚假唤醒
            return false;                                      // 超时空返回
        }
        out = std::move(q_.front());
        q_.pop_front();
        return true;
    }

    std::size_t watermark() const override {
        std::lock_guard<std::mutex> g(m_);
        return q_.size();
    }

private:
    mutable std::mutex m_;                 // 保护 q_
    std::condition_variable cv_;           // 消费者等待/生产者唤醒
    std::deque<T> q_;                      // 有界 FIFO 元素
    std::size_t capacity_;                 // 元素条数封顶(至少 1)
    DropPolicy drop_;                      // 队满策略
    std::function<void(T&)> onDiscard_;    // S-2: 被淘汰旧元素的资源回收钩子(默认空)
};

} // namespace iotbox

#endif // IOTBOX_QUEUES_H