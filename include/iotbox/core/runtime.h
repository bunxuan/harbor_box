// runtime.h — 统一运行时：设备状态快照 + 单线程 actor 基座 + 有界队列工厂
//
// 并发模型（本框架的唯一规则）：
//   "单元 = 常驻线程上的顺序处理者；单元之间只经有界队列传数据，绝不共享可变状态。"
//
//   线程数在装配期由 ResourceProfile 定死，运行期不增不减、不改拓扑。
//   过载的唯一出口是队列策略（DISCARD_OLDEST / DISCARD_NEWEST / REJECT），不是加线程：
//   帧的截止期是毫秒级，改线程数的生效时间也是毫秒级，加线程只是把排队换个地方。
//   需要"零入队"时，正确做法是把两个单元合并成一个（同一个 handleNow 内顺序调用），
//   而不是引入同线程直通链路——那等于用"生产者被拖住"换掉"队列吸收抖动"。
#ifndef IOTBOX_RUNTIME_H
#define IOTBOX_RUNTIME_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

#include "iotbox/core/common.h"
#include "iotbox/core/queues.h"

namespace iotbox {

// ————————————————————————————————————————————————
//  设备状态快照：状态是"最新值"不是"消息"——用 mutex 保护一份拷贝。
//  适用：设备状态/指标这类更新频率远低于 HTTP/采集耗时、允许读到旧值但不允许数据竞争的多读少写场景。
//  旧 seqlock 里非原子 data_ 的并发读写是形式 UB；设备数量/更新频率下 mutex 开销可忽略。
// ————————————————————————————————————————————————
struct MetricsSnapshot { std::int64_t v0 = 0, v1 = 0, v2 = 0; };   // 三个泛化指标槽(温度/转速/电流...)
struct DeviceStatus {
    DeviceState     state   = DeviceState::UNKNOWN;   // 设备在线态
    std::int64_t    ts      = 0;                       // 最近发布时间戳
    std::uint32_t   version = 0;                       // 单调版本, 供读方判新旧
    MetricsSnapshot metrics;                           // 附带指标
};

class DeviceStatusCache final {
public:
    // publish 与 snapshot 都在同一把锁下，读到的始终是一致快照。
    void publish(const DeviceStatus& s) {
        std::lock_guard<std::mutex> g(mtx_);
        version_ += 2u;                                 // 保持旧的版本步长语义(2,4,6...)
        data_ = s;
        data_.version = version_;
    }
    DeviceStatus snapshot() const {
        std::lock_guard<std::mutex> g(mtx_);
        return data_;
    }
private:
    mutable std::mutex mtx_;
    std::uint32_t version_ = 0;
    DeviceStatus data_;
};

class RuntimeManager;   // 前置声明: 单元 init 时向资源工厂要队列

// ————————————————————————————————————————————————
//  业务单元契约：一个单元 = 一条输入队列 + N 条常驻线程 + 一个纯处理函数。
//  线程数由画像在装配期给定；接口不提供运行期增减，避免"拓扑可变"带来的隐藏状态。
// ————————————————————————————————————————————————
class IWorkerUnit {
public:
    virtual ~IWorkerUnit() = default;
    virtual UnitId id() const = 0;
    virtual void   init(RuntimeManager& rt) = 0;             // 申请本单元输入队列
    virtual void   configure(const UnitProfile& p) = 0;      // 队列容量/丢弃策略/线程数
    virtual int    post(const Task& t) = 0;                  // 投递: 入本单元输入队列
    virtual int    start() = 0;                              // 起 profile.thread.initThreads 条常驻线程
    virtual void   stop() = 0;                               // 置停止标志并 join
    virtual void   handleNow(Task& t) = 0;                   // 子类只写这一个纯业务函数
};

// actor 基座：把"输入队列 + 固定线程 + 循环体"沉淀成通用能力，子类只写 handleNow。
class WorkerUnitBase : public IWorkerUnit, public IMetricsSource {
public:
    ~WorkerUnitBase() override { stop(); }

    void init(RuntimeManager& rt) override;                  // 建输入队列(BoundedQueue, 可 MPMC)
    void configure(const UnitProfile& p) override { profile_ = p; }

    int  post(const Task& t) override;                       // 拷贝入队(生产者侧)
    int  start() override;                                   // 起 threads_ 条线程(幂等)
    void stop() override;                                    // 关停并 join 全部线程
    void handleNow(Task&) override {}                        // 子类覆写: 真正的处理逻辑
    UnitMetrics metrics() const override;                    // 队列 + handleNow 统一观测

    QueueHandle<Task>& inputQueue() { return input_; }       // 装配期接线/观测用

protected:
    void runLoop();                                          // waitPop(50ms) -> handleNow(计时)

    UnitProfile         profile_{};
    QueueHandle<Task>   input_;                 // 本单元输入队列
    std::uint32_t       threads_ = 1;           // 装配期定死的线程数
    std::atomic<bool>   running_{false};
    std::mutex          poolMtx_;               // 保护 pool_ 的一次性构建
    std::vector<std::thread> pool_;             // 常驻线程(起好后不再变动)
    UnitRunStats        runStats_;              // handleNow 处理次数/耗时(原子累加)
};

// ————————————————————————————————————————————————
//  强类型单元基座：与 WorkerUnitBase 同一套"有界队列 + 固定线程 + waitPop -> handleNow"语义，
//  区别只在队列元素是业务强类型消息 Msg，而不是通用 Message/Task。
//  用途：只做内部契约的单元(巡检的采图/推理/编排者)之间用编译期结构体通信，不经过 JSON 和话题字符串。
//  面向总线的单元仍继承 WorkerUnitBase(如 PersonOrchestrator / DeviceControlService)。
// ————————————————————————————————————————————————
template <class Msg>
class TypedUnitBase : public IMetricsSource {
public:
    virtual ~TypedUnitBase() { stop(); }

    void configure(const UnitProfile& p) { profile_ = p; }

    UnitMetrics metrics() const override {                   // 输入队列 + handleNow 统一观测
        UnitMetrics m;
        if (input_) m.queue = input_->metrics();
        runStats_.fill(m);
        return m;
    }

    void init(RuntimeManager& rt);                           // 建输入队列(MPMC BoundedQueue)；定义见 RuntimeManager 之后

    int post(const Msg& m) {                                 // 拷贝入队(生产者侧; 仅可拷贝消息类型可用)
        if constexpr (std::is_copy_constructible_v<Msg>) {
            if (!input_) return -1;
            Msg copy = m;
            return input_->tryPush(std::move(copy)) ? 0 : -1; // -1 表示满且策略拒绝入队(背压)
        } else {
            (void)m;
            return -1;
        }
    }

    int post(Msg&& m) {                                      // 移动入队(生产者不再需要 m 时)
        if (!input_) return -1;
        return input_->tryPush(std::move(m)) ? 0 : -1;      // false: 未入队, 调用方仍持有资源
    }

    int start() {                                            // 起 threads_ 条线程(幂等)
        std::lock_guard<std::mutex> g(poolMtx_);
        if (!pool_.empty()) return static_cast<int>(pool_.size());
        running_.store(true, std::memory_order_release);
        try {
            for (std::uint32_t i = 0; i < threads_; ++i)
                pool_.emplace_back(&TypedUnitBase::runLoop, this);
        } catch (...) {
            // 线程创建失败: 回收已起线程, 不让半启动状态挂在对象上。
            running_.store(false, std::memory_order_release);
            for (auto& th : pool_) if (th.joinable()) th.join();
            pool_.clear();
            return -1;
        }
        return static_cast<int>(threads_);
    }

    virtual void stop() {                                    // 置停止标志并 join(幂等)
        std::lock_guard<std::mutex> g(poolMtx_);
        running_.store(false, std::memory_order_release);
        for (auto& th : pool_) {
            if (!th.joinable()) continue;
            // 正常由外部/析构线程 stop；若在工作线程自调用，只能 detach，避免 join 自己死锁。
            if (th.get_id() == std::this_thread::get_id()) th.detach();
            else th.join();
        }
        pool_.clear();
    }

    QueueHandle<Msg>& inputQueue() { return input_; }        // 装配期接线/观测/丢弃钩子

protected:
    void runLoop() {                                         // waitPop(50ms) -> handleNow(计时)
        Msg t;
        while (running_.load(std::memory_order_relaxed)) {
            if (!input_ || !input_->waitPop(t, 50)) continue;
            const auto start = std::chrono::steady_clock::now();
            try {
                handleNow(t);                                // 真正业务在子类
            } catch (...) {
                runStats_.record(elapsedUsSince(start), false);
                throw;                                       // 保持原有异常语义，不吞异常
            }
            runStats_.record(elapsedUsSince(start), true);
        }
    }
    virtual void handleNow(Msg&) = 0;                        // 子类只写这一个纯业务函数

    UnitProfile         profile_{};
    QueueHandle<Msg>    input_;                              // 本单元输入队列
    std::uint32_t       threads_ = 1;                        // 装配期定死的线程数
    std::atomic<bool>   running_{false};
    std::mutex          poolMtx_;                            // 保护 pool_ 的一次性构建
    std::vector<std::thread> pool_;                          // 常驻线程(起好后不再变动)
    UnitRunStats        runStats_;                           // handleNow 处理次数/耗时(原子累加)
};

// ————————————————————————————————————————————————
//  资源工厂：装配期唯一建队列的地方。不持有线程、不起后台线程、不做运行期决策。
// ————————————————————————————————————————————————
class RuntimeManager final {
public:
    void init(const ResourceProfileSet& ps) { profiles_ = ps; }   // 只记画像, 不起线程
    const ResourceProfileSet& profiles() const { return profiles_; }

    // 缓冲侧：装配期唯一建队列的地方, 统一交出 BoundedQueue(mutex + deque, 可 MPMC)。
    //   capacity/drop 两项直接取自 UnitProfile.queue。
    template <class T>
    QueueHandle<T> createQueue(const QueueProfile& p) {
        return std::make_shared<BoundedQueue<T>>(p.capacity, p.drop);
    }

private:
    ResourceProfileSet profiles_{};
};

template <class Msg>
void TypedUnitBase<Msg>::init(RuntimeManager& rt) {
    input_ = rt.createQueue<Msg>(profile_.queue);
    threads_ = profile_.thread.initThreads ? profile_.thread.initThreads : 1u;
}

} // namespace iotbox

#endif // IOTBOX_RUNTIME_H
