// queues.h — 并发底座：统一队列契约 IQueue + 块数组实现(BlockArrayQueue)
//
// 只保留一种实现：mutex + condvar 的块数组队列, 可安全 MPMC。
//   为什么删掉热路径无锁环(SPSC)：本链速率是"秒级几次", 锁竞争测不出来;
//   单生产者单消费者的理论收益, 换不回"两套实现 + 选路校验"的维护成本。
//   将来真出现热路径(每秒 >1e4 条、或实测到 tryPush 锁等待)时再引入, 不预留。
//
// 硬规约在本文件的体现：
//   #1 队列不搬大对象     —— 这里只搬 FrameHandle/Task 等小值，大帧在 L3 帧池；
//   #2 块大小建议取 2 的幂 —— 便于估算块数与峰值内存；
//   #3 互斥交给 mutex      —— 不再手工对齐 cache 线；
//   #4 水位替代无限增长     —— watermark() + maxBlocks_ 封顶；
//   #5 背压策略显式枚举     —— DropPolicy 由构造传入，不写死。
#ifndef IOTBOX_QUEUES_H
#define IOTBOX_QUEUES_H

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <vector>

#include "iotbox/core/common.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  统一队列契约：非阻塞推 / 带超时弹 / 水位 / 丢弃回收钩子。
// ————————————————————————————————————————————————
template <class T>
class IQueue {
public:
    virtual ~IQueue() = default;
    virtual bool        tryPush(T&& v)                  = 0;  // 满时按 DropPolicy 处理并返回是否成功
    virtual bool        waitPop(T& out, int timeoutMs)  = 0;  // 空则最多等 timeoutMs；超时返回 false
    virtual std::size_t watermark() const               = 0;  // 当前滞留元素数，供动态调参/告警
    // S-2: 资源回收钩子。队列在背压下静默丢弃某元素时, 用它归还该元素隐含持有的资源(如帧槽)。
    //   BLOCK 直接拒绝入队、由生产者负责, 不触发本钩子; 只有"静默丢"的策略才会调。
    virtual void        setDiscardHook(std::function<void(T&)>) {}
};

// 队列句柄：统一以接口指针(shared_ptr)持有，生产/消费两侧共享同一个队列对象。
template <class T>
using QueueHandle = std::shared_ptr<IQueue<T>>;

// ============================================================
//  块数组队列(BlockArray)
//  结构 = 若干"定长块"组成的链表：尾块满 -> 动态申请新块；头块取空 -> 立即归还。
//  负载高自动扩(多挂几块)、低自动缩(还掉空块)，永不做"整体 realloc 拷贝"，
//  从而在"信令/指令/落盘"这类偶发突发下把内存抖动降到最低。
//
//  正确性优先：mutex+condvar，可安全 MPMC。
//  若某天确需无锁 MPMC，请改用成熟库(moodycamel/folly/boost::lockfree/DPDK rte_ring)，
//  对照见架构文档"读库对照"一节——先手写一遍这里，再读那些库才知道它们在解决什么。
// ============================================================
template <class T>
class BlockArrayQueue final : public IQueue<T> {
    // 块：一段预 reserve 的定长区，避免块内 vector 频繁 realloc
    struct Block {
        std::vector<T> items;
        explicit Block(std::size_t cap) { items.reserve(cap); }
    };

public:
    // blockSize: 每块容量(建议 2 的幂)；maxBlocks: 块数封顶(0=不封顶, 不推荐)；
    // drop: 达封顶时的背压策略。
    explicit BlockArrayQueue(std::uint32_t blockSize = 1024,
                             std::uint32_t maxBlocks = 0,
                             DropPolicy drop = DropPolicy::BLOCK)
        : blockSize_(blockSize ? blockSize : 1u),
          maxBlocks_(maxBlocks), drop_(drop) {}

    // S-2: 注册"被丢弃元素回收回调"。队列丢弃一个元素时(背压/拒绝)会调用它, 让上层有机会
    //   归还该元素隐含的资源(典型: 帧任务携带 FrameHandle, 丢任务须 pool.release 否则池漏空)。
    //   约定: 在启动消费者线程之前设置, 运行期只读, 故不加锁。
    void setDiscardHook(std::function<void(T&)> f) override { onDiscard_ = std::move(f); }

    bool tryPush(T&& v) override {
        std::lock_guard<std::mutex> g(m_);
        if (atCapLocked()) {                                       // 到达块数封顶(硬规约#4)
            if (drop_ == DropPolicy::DISCARD_OLDEST) {
                dropOneOldestLocked();                             // 丢"最旧的一个"(逐元素, 触发回收钩子)
            } else if (drop_ == DropPolicy::DISCARD_NEWEST) {
                if (onDiscard_) onDiscard_(v);                     // 新来者被拒 -> 也要回收它隐含的资源
                return false;                                      // 丢新来者
            }
            // BLOCK：无锁 try 语义下仍返回 false，由带等待的 push 路径或上层处理背压
            if (drop_ == DropPolicy::BLOCK) return false;
        }
        if (blocks_.empty() || blocks_.back()->items.size() >= blockSize_)   // 尾块已满/无块
            blocks_.push_back(std::make_unique<Block>(blockSize_));          // 动态申请尾块
        blocks_.back()->items.emplace_back(std::move(v));                    // 就地构造入队
        ++size_;
        cv_.notify_one();                                                      // 唤醒一个等待的消费者
        return true;
    }

    bool waitPop(T& out, int timeoutMs) override {
        std::unique_lock<std::mutex> lk(m_);
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs),
                          [&] { return size_ > 0; }))                          // 谓词防虚假唤醒
            return false;                                                      // 超时空返回
        out = std::move(blocks_.front()->items[headPos_++]);                   // 从头块顺序取
        --size_;
        if (headPos_ >= blocks_.front()->items.size()) {                       // 头块耗尽
            blocks_.pop_front();                                               // 归还头块(自动缩容)
            headPos_ = 0;                                                      // 消费位回到新头块起点
        }
        return true;
    }

    std::size_t watermark() const override {
        std::lock_guard<std::mutex> g(m_);
        return size_;                                                          // 精确长度(有锁, 冷路径可接受)
    }

private:
    bool atCapLocked() const { return maxBlocks_ && blocks_.size() >= maxBlocks_; }
    // 精确丢弃"最旧的一个元素": 触发回收钩子 -> 前进头游标 -> 头块空则整块归还; size 恰好 -1。
    //   (旧实现 pop 整块却只 --size_, 水位记账错位; 帧语义下也必须逐帧丢, 不能成块丢。)
    void dropOneOldestLocked() {
        if (blocks_.empty()) return;
        T& victim = blocks_.front()->items[headPos_];
        if (onDiscard_) onDiscard_(victim);                    // 先回收该元素隐含资源(如 release 帧)
        ++headPos_;
        if (headPos_ >= blocks_.front()->items.size()) {       // 该头块已消费完
            blocks_.pop_front();
            headPos_ = 0;
        }
        if (size_ > 0) --size_;                                // 精确扣减一
    }

    mutable std::mutex m_;                    // 保护以下所有非原子字段
    std::condition_variable cv_;              // 消费者等待/生产者唤醒
    std::list<std::unique_ptr<Block>> blocks_;// 块数组(链)：头缩尾扩, O(1) 增删块
    std::uint32_t blockSize_;                 // 每块容量
    std::uint32_t maxBlocks_;                 // 块数封顶(0=不封顶)
    DropPolicy    drop_;                      // 封顶时的背压策略
    std::size_t   size_    = 0;               // 当前元素总数(水位来源)
    std::size_t   headPos_ = 0;               // 头块内的消费游标
    std::function<void(T&)> onDiscard_;       // S-2: 元素被丢弃时的资源回收钩子(默认空)
};

} // namespace iotbox

#endif // IOTBOX_QUEUES_H
