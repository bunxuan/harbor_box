// business.cpp — L2 业务层共用实现：句柄/检测结果与 Message 的互转、流服务、检测单元、设备控制
//
// 巡检编排者与它的执行单元已拆到 inspection/ 下：
//   inspection_orchestrator.cpp  装配 / handleNow 分派 / markDone / abortRoutes
//   inspection_route.cpp         命令 JSON -> ChannelRoute 计划
//   inspection_events.cpp        采图与识别回流 -> 判定 -> 上报
//   inspection_units.cpp         PresetCapturer / YyCaptureUnit / YyInferUnit
// 本文件只留与"哪个业务"无关的 L2 通用件。
#include "iotbox/business/business.h"
#include "iotbox/core/logx.h"

#include <cstring>

namespace iotbox {

// ==================================================================
//  句柄 / 检测结果 与 Message 的互转(只搬 8 字节句柄或几个标量, 从不搬大帧)
// ==================================================================
void packHandle(Message& m, const FrameHandle& h) {
    m.payload.bytes.resize(8);
    std::memcpy(m.payload.bytes.data(),     &h.index, 4);   // 前 4 字节: 槽下标
    std::memcpy(m.payload.bytes.data() + 4, &h.epoch, 4);   // 后 4 字节: 代数
}
FrameHandle unpackHandle(const Message& m) {
    FrameHandle h;                                          // 默认 {0,0}=空句柄
    if (m.payload.bytes.size() >= 8) {
        std::memcpy(&h.index, m.payload.bytes.data(),     4);
        std::memcpy(&h.epoch, m.payload.bytes.data() + 4, 4);
    }
    return h;
}
static JsonPtr detectionToJson(DeviceId dev, const Detection& d) {
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["label"]  = Json(d.label);
    j["score"]  = Json(static_cast<double>(d.score));
    j["x"] = Json(d.x); j["y"] = Json(d.y); j["w"] = Json(d.w); j["h"] = Json(d.h);
    return makeJson(std::move(j));
}
void packDetection(Message& m, DeviceId dev, const Detection& d) {
    m.type = MsgType::EVENT;
    m.payload.json = detectionToJson(dev, d);
}
Detection unpackDetection(const Message& m) {
    Detection d;
    if (m.payload.json) {
        const Json& j = *m.payload.json;
        d.device = static_cast<DeviceId>(j["device"].asInt(0));
        d.label  = j["label"].asString("");
        d.score  = static_cast<float>(j["score"].asNumber(0));
        d.x = static_cast<float>(j["x"].asNumber(0)); d.y = static_cast<float>(j["y"].asNumber(0));
        d.w = static_cast<float>(j["w"].asNumber(0)); d.h = static_cast<float>(j["h"].asNumber(0));
    }
    return d;
}

// ==================================================================
//  帧预处理 / 后处理
// ==================================================================
bool FramePreprocessor::run(const FrameHandle& in, FrameHandle& out, IPlatformHal* hal, FrameBlockPool& pool) {
    if (!hal) return false;
    // RGA: 缩放/格式转换, 产出新的 out 槽(演示不改变尺寸参数, 生产传目标宽高)
    return hal->rgaTransform(in, 0, 0, out, pool) == 0 && static_cast<bool>(out);
}
void FramePostprocessor::annotate(const FrameHandle&, const Detection&) {
    // 生产: 用 Cairo/RGA 把框画到帧上(demo 省略, 保持零拷贝帧不被破坏)
}
void FramePostprocessor::slice(const FrameHandle& roi, ByteBuffer& out) {
    (void)roi;
    out.data.clear();                          // 生产: 按检测框裁 ROI 编码 JPEG
}

// ==================================================================
//  StreamService(取帧 -> 预处理 -> 送检)
// ==================================================================
void StreamService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
void StreamService::attach(IFrameSource* src, FrameBlockPool* pool, IPlatformHal* hal, DetectUnit* detect) {
    src_ = src; pool_ = pool; hal_ = hal; detect_ = detect;
}
bool StreamService::requestCapture(DeviceId dev, int frames) {
    device_ = dev;
    Task t; t.type = MsgType::COMMAND; t.payload.topic = "stream/capture";
    Json j = Json::object();
    j["device"] = Json(static_cast<std::int64_t>(dev));
    j["frames"] = Json(static_cast<std::int64_t>(frames));
    t.payload.json = makeJson(std::move(j));
    return post(t) == 0;                        // 投进自身队列, 由本单元线程处理
}
void StreamService::handleNow(Task& t) {
    if (t.payload.topic != "stream/capture" || !src_ || !pool_ || !detect_) return;
    const int frames = t.payload.json ? static_cast<int>((*t.payload.json)["frames"].asInt(1)) : 1;
    for (int i = 0; i < frames; ++i) {
        FrameHandle raw;
        if (!src_->grab(raw, 0)) break;         // 池空则丢弃本轮(背压, 硬规约#5)
        // 预处理: RGA 产出新的 proc 槽
        FrameHandle proc;
        const bool ok = pre_.run(raw, proc, hal_, *pool_);
        pool_->release(raw);                     // raw 已被 proc 取代 -> 归还(refs0 回池)
        if (!ok) continue;
        // 交给检测: retain 后入队, 再 release 本地句柄 —— 净效果队列里持 1 个引用
        pool_->retain(proc);
        Task d; d.type = MsgType::EVENT; d.payload.topic = "detect/frame";
        packHandle(d, proc);
        detect_->post(d);
        pool_->release(proc);                    // 本地不再持有, 所有权已移交给检测队列
        ++pumped_;
    }
}

// ==================================================================
//  RknnInferenceEngine + DetectUnit(多线程消费同一输入队列)
// ==================================================================
bool RknnInferenceEngine::load(const std::string& modelPath, int coreId) {
    model_ = modelPath; coreId_ = coreId; modelId_ = coreId + 100;   // 仿真: 用核号派生模型 id
    return true;
}
bool RknnInferenceEngine::infer(IPlatformHal* hal, const FrameHandle& in,
                                std::vector<Detection>& out, FrameBlockPool& pool) {
    if (!hal) return false;
    hal->npuRun(modelId_, in, out, pool);       // 前向 + NMS(仿真只读帧产假结果)
    return true;
}
void DetectUnit::init(RuntimeManager& rt) {
    WorkerUnitBase::init(rt);                   // 建输入队列(供多 worker 共同 waitPop)
    // S-3(RK3588 适配): 不在此预建固定数量引擎。
    //   旧写法按 profile_.thread.initThreads new N 个 engine, 但 init 早于 start(),
    //   运行期真实线程数与预建数一旦不一致, 多个线程就会摸到同一 RKNN context -> NPU 上串扰/崩溃。
    //   改由 handleNow 里每个工作线程 lazily 建自己的专属上下文(见下), 引擎数天然 == 活跃线程数。
}
void DetectUnit::attach(FrameBlockPool* pool, IPlatformHal* hal, InspectionOrchestrator* orch, DeviceId dev) {
    pool_ = pool; hal_ = hal; orch_ = orch; device_ = dev;
    // 探测本机 NPU 核数(绑核轮询用); 无 HAL 或异常值兜底为 1。
    coreCount_ = hal ? hal->npuCoreCount() : 1;
    if (coreCount_ < 1) coreCount_ = 1;
    // S-2: 接线背压丢帧钩子 —— detect 输入队列满而按 DropPolicy 静默丢弃某帧任务时,
    //   必须归还该任务持有的帧槽引用, 否则帧池被漏光的引用耗尽, 最终 grab 恒失败(全链路卡死)。
    if (input_) {
        FrameBlockPool* p = pool_;
        input_->setDiscardHook([p](Task& t) {
            if (!p) return;
            const FrameHandle h = unpackHandle(t);
            if (h) p->release(h);            // 仅 detect/frame 带有效句柄; 其它 topic 句柄为空, 跳过
        });
    }
}
int DetectUnit::start() {
    // 唯一天生多线程单元: 按画像 initThreads 起 N 个消费者并行从同一队列取帧
    return WorkerUnitBase::start();
}
void DetectUnit::handleNow(Task& t) {
    if (t.payload.topic != "detect/frame" || !pool_) return;
    FrameHandle h = unpackHandle(t);
    // S-3: 每个工作线程首次进入时 lazily 建一个专属 RKNN 上下文(thread_local), 线程结束自动析构。
    //   核号用原子游标对 coreCount_ 取模轮询分配; 线程数多于核数时多余线程时分复用同一核,
    //   但各自持有独立 context, 绝不共享(避免 RKNN 多线程共用 context 的串扰)。
    thread_local std::unique_ptr<RknnInferenceEngine> eng;
    if (!eng) {
        const std::size_t c = coreCursor_.fetch_add(1, std::memory_order_relaxed)
                              % static_cast<std::size_t>(coreCount_);
        eng = std::make_unique<RknnInferenceEngine>();
        eng->load(modelPath_, static_cast<int>(c));   // 绑定第 c 个 NPU 核
    }
    std::vector<Detection> dets;
    eng->infer(hal_, h, dets, *pool_);
    pool_->release(h);                          // 推理读完 -> 归还本帧(若无人共享则回池)
    for (auto& d : dets) {
        Task r; r.payload.topic = "evt/detect";
        packDetection(r, device_, d);
        if (orch_) orch_->post(r);              // 结果回流编排者(经其输入队列, 线程安全)
        detections_.fetch_add(1);
    }
}
void DetectUnit::detect(const FrameHandle& h, std::vector<Detection>& out) {
    if (!pool_) return;
    // 旁路同步检测(非流水线, 低频复核): 用一把锁串行化独占 bypass_ 上下文, 与多线程流水线的
    //   thread_local 引擎互不干扰, 同样保证"一个 context 同一时刻只被一个线程用"。
    std::lock_guard<std::mutex> g(bypassMtx_);
    if (!bypass_) {
        bypass_ = std::make_unique<RknnInferenceEngine>();
        bypass_->load(modelPath_, 0);           // 固定绑 0 核(不参与流水线竞争)
    }
    bypass_->infer(hal_, h, out, *pool_);
    pool_->release(h);
}

// ==================================================================
//  DeviceControlService(读传感器 / 串行化控制下发)
// ==================================================================
void DeviceControlService::init(RuntimeManager& rt) { WorkerUnitBase::init(rt); }
int DeviceControlService::readSensor(DeviceId id, MetricsSnapshot& out) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    out = d->status().metrics;                   // 走无锁快照, 不阻塞设备采集线程
    return 0;
}
int DeviceControlService::control(DeviceId id, const std::string& action,
                                  double pan, double tilt, double zoom) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    // demo 采用同步直通以保证巡检步骤顺序; 生产可改 post() 进 commandQueue_ 串行下发。
    Command cmd; cmd.type = MsgType::COMMAND; cmd.payload.topic = "cmd/device";
    Json a = Json::object();
    a["action"] = Json(action); a["pan"] = Json(pan); a["tilt"] = Json(tilt); a["zoom"] = Json(zoom);
    return d->control(cmd, makeJson(std::move(a)));
}
int DeviceControlService::control(DeviceId id, const std::string& action, JsonPtr args) {
    if (!devices_) return -1;
    IDevice* d = devices_->find(id);
    if (!d) return -2;
    Command cmd; cmd.type = MsgType::COMMAND; cmd.payload.topic = "cmd/device";
    if (args && (*args)["action"].asString("").empty()) {
        Json copy = *args;
        copy["action"] = Json(action);
        return d->control(cmd, makeJson(std::move(copy)));
    }
    return d->control(cmd, args);
}
void DeviceControlService::handleNow(Task& t) {
    // 若走队列化控制路径(生产), 控制指令在此消费并串行执行
    (void)t;
}

} // namespace iotbox
