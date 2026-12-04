// business.h — L2 业务层。上层=编排者(只发号施令); 下层=三大能力服务(流媒体/AI检测/设备控制)。
//
// 每个服务封成一个 IWorkerUnit：线程数在装配期由画像定死;
//   唯有 DetectUnit(AI 目标检测)天生多线程(多 NPU 核/多模型), 但用同一 IWorkerUnit 抽象。
// 策略与机制分离：InspectionOrchestrator 只决定"做什么"(走到哪、看哪、何时判定),
//   StreamService/DetectUnit/DeviceControlService 与各 IDevice 只负责"怎么做"。
//
// 帧的跨单元流转：Task(Message) 里只带 8 字节 FrameHandle；帧本体始终在 L3 帧池。
//   引用纪律(demo 采用): 生产者 grab(refs=1) -> retain 后入队再 release 本地句柄
//   (refs 仍=1, 交给队列的消费者) -> 消费者用完 release(refs=0 回池)。
//   多消费者共享同一帧则各自 retain/release(见《交互下钻设计.md》§1)。
#ifndef IOTBOX_BUSINESS_H
#define IOTBOX_BUSINESS_H

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "iotbox/core/common.h"
#include "iotbox/core/queues.h"
#include "iotbox/core/runtime.h"
#include "iotbox/driver/driver.h"
#include "iotbox/presentation/presentation.h"
#include "iotbox/business/inspection_judge.h"   // 巡检判定/推理接口(仅依赖 driver/json)

namespace iotbox {

// ————————————————————————————————————————————————
//  帧句柄 / 检测结果 在 Message 里的打包(仅 8 字节句柄或几个字段, 不搬大帧)
// ————————————————————————————————————————————————
void        packHandle(Message& m, const FrameHandle& h);   // 句柄 -> payload.bytes
FrameHandle unpackHandle(const Message& m);                 // payload.bytes -> 句柄
void        packDetection(Message& m, DeviceId dev, const Detection& d);  // 结果 -> payload.json
Detection   unpackDetection(const Message& m);

// ————————————————————————————————————————————————
//  巡检数据模型(JSON 可序列化)
// ————————————————————————————————————————————————
// 预置位状态：自动对齐只能产出 DRAFT，绝不直接覆盖正式表。
// 正式表里的预置位默认 CONFIRMED（手写配置/人工确认过的），语义不变。
enum class PresetStatus { DRAFT, CONFIRMED };

struct Preset {
    std::string  id;
    std::string  name;
    double       pan = 0, tilt = 0, zoom = 0;
    PresetStatus status = PresetStatus::CONFIRMED;
};struct Waypoint { DeviceId deviceId = 0; std::string presetId; int dwellMs = 3000; int frames = 3;
                  JsonPtr focusParams; };                  // 巡检路径中的一个驻留点
struct Route    { std::string id; std::vector<Waypoint> waypoints; };  // 一条巡检路线
struct InspectionTask {
    Route route;
    std::string schedule;              // cron 或触发条件
    std::vector<DeviceId> cameraSet;   // 本次涉及的相机
    JsonPtr alarmPolicy;               // 本次采用的告警策略
};

// ————————————————————————————————————————————————
//  上层 · 编排辅助器
// ————————————————————————————————————————————————
class PresetManager final {                    // 预置位表(设备 -> 一组预置位)
public:
    void setPreset(DeviceId, const Preset&);
    const Preset* find(DeviceId, const std::string& presetId) const;
    bool gotoPreset(DeviceId, const std::string& presetId);   // -> PtzDevice.control(GOTO_PRESET)
    void bindPtz(DeviceId cam, DeviceId ptz) { camPtz_[cam] = ptz; }  // 相机与云台的从属关系
    DeviceId ptzFor(DeviceId cam) const {                              // 查该相机对应云台(无则返回 0)
        auto it = camPtz_.find(cam); return it == camPtz_.end() ? 0 : it->second;
    }

    // —— 自动对齐产出：只进 DRAFT 区，与正式表同表不同态，确认后才生效 ——
    // 返回生成的候选 id；同名/同参数重复产出时复用已有 id，避免候选表无限膨胀。
    std::string addDraft(DeviceId cam, const Preset& p);
    bool        confirm(DeviceId cam, const std::string& id);
    std::size_t candidateCount(DeviceId cam) const;
private:
    std::unordered_map<DeviceId, std::vector<Preset>> table_;   // 预置位表
    std::unordered_map<DeviceId, DeviceId> camPtz_;             // 相机 -> 其云台设备
};

class StreamParamManager final {               // 取流参数装配
public:
    // 设定从 NVR/摄像头取哪路/码流/分辨率/时段 -> 目标设备.configure(mediaParams)
    bool configureSource(DeviceId, const JsonPtr& mediaParams);
};

class PolicyEngine final {                     // 告警策略(演示: 类别->是否告警 + 分数门限)
public:
    void addRule(const std::string& label, float minScore);   // 命中该类别且分数达标即告警
    bool evaluate(const Detection& det) const;                // 命中规则返回 true
    std::size_t ruleCount() const { return rules_.size(); }
private:
    struct Rule { std::string label; float minScore; };
    std::vector<Rule> rules_;
};

// 巡检执行的阶段(编排状态机的状态)
enum class InspPhase { IDLE, MOVING, CAPTURING, DETECTING, DONE };

// 前向声明: InspectionOrchestrator 用指针持有控制服务/永耀单元, 而它们在文件后半才定义。
// 不加这一行, GCC 会把它们当成未声明类型(int*)。
class DeviceControlService;
class YyCaptureUnit;
class YyInferUnit;

// ————————————————————————————————————————————————
//  上层 · 编排者(单线程 actor)
//  收外部指令(cmd/inspection) -> 走到预置位 -> 令取流 -> 收检测结果 -> 判定 -> 联动/落盘
// ————————————————————————————————————————————————
class InspectionOrchestrator final : public WorkerUnitBase {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager& rt) override;             // 建输入队列 + 订阅检测回流
    void   handleNow(Task& t) override;                   // 统一处理入口(cmd/inspection 或 evt/detect)
    void   submitTask(const InspectionTask&);             // 外部注入一个巡检任务(演示直接调用)
    void   onDetection(const Detection&);                 // 结果 -> 策略 -> 联动/上报/落盘

    // 装配期依赖注入(显式布线, 便于阅读依赖方向)
    void attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                class StreamService* stream, class DetectUnit* detect,
                DeviceControlService* control, class StorageUnit* evStore);

    // —— 装配期配置辅助(供 boot 灌入预置位/云台映射/告警规则) ——
    void addPreset(DeviceId cam, const Preset& p) { presets_.setPreset(cam, p); }
    void bindPtz(DeviceId cam, DeviceId ptz)      { presets_.bindPtz(cam, ptz); }
    void addAlarmRule(const std::string& label, float minScore) { policy_.addRule(label, minScore); }

    // —— 巡检任务: 编排者只做"发号令+判定+上报", 采图/推理各是一个独立单元 ——
    // cmd/inspection 载荷带 tasks[] 走此路径; 富结构触发(submitTask)走 Route/Waypoint。
    // 单通道用法(演示/测试) + 多通道用法(每通道一个采图单元，各自独占线程)都支持。
    void attachInspectionUnits(YyCaptureUnit* cap, YyInferUnit* inf);
    void attachInspectionUnits(const std::vector<YyCaptureUnit*>& caps, YyInferUnit* inf);
    void setCalibration(int channel, int busId, const YyCalibration& cal);
    void setStandardRoot(const std::string& root) { standardRoot_ = root; }
    void setChannelMap(const std::string& businessChannel, int localChannel);  // camera.json 映射
    void setReportToken(const std::string& t) { reportToken_ = t; }
    void requestStop();                                   // cmd/inspection-stop 直通置位(低延迟)
    std::size_t reportCount()    const { return reportCount_; }
    std::size_t processedCount() const { return processedCount_; }
    std::size_t abortedCount()   const { return abortedCount_; }

    InspPhase phase() const { return phase_; }
    std::size_t alarms() const { return alarmCount_; }
private:
    struct ChannelRoute;                                   // 前向声明(方法签名先引用)
    void runInspection(const InspectionTask& t);          // 逐 waypoint 推进(demo 内同步驱动)

    // —— 巡检任务: Route 驱动(一次投整条路线, 采图单元按 waypoint 顺序执行) ——
    //   采图不再"一步一乒乓": 编排者投一条 Route 即返回, 事件只用于判定/计数/上报。
    void beginBatch(Json& cmdJson);                       // 把 tasks[] 折成 N 条 ChannelRoute 并下发
    bool dispatchRoute(ChannelRoute& r);                  // 按 localChannel 投给对应采图单元
    void onCaptured(Task& t);                             // 收到帧 -> 投推理; 失败则计 skipped
    void onRecognized(Task& t);                           // 收到识别 -> 判定 -> 上报 -> 计数
    void markDone(const std::string& routeId);            // 该 route 的 judged+skipped 到齐?
    void abortRoutes();                                   // 停止: 通知各采图单元在 waypoint 边界退出

    // —— 任务状态(固化快照, 运行期不再读 payload) ——
    struct ChannelPreset {
        int         presetSn = 0;   // 设备侧预置位号(goto 用)
        int         busId    = 0;   // 业务侧ID(上报归账用)
        std::string name;           // 预置位名(报告用)
        std::string standardImg;    // 标准图路径/标签(offset 用)
    };
    struct ChannelRoute {
        std::string taskId;         // 一条命令的任务号(message_id), 用于作废在途结果
        std::string taskName, sipId, channel, alarmUpload;
        int         localChannel = 1;
        std::vector<ChannelPreset> presets;
    };
    struct RouteContext {
        ChannelRoute route;
        std::size_t judged  = 0;    // 已判定/已上报
        std::size_t skipped = 0;    // 采图失败/无标定
        bool        done    = false;
    };

    std::vector<RouteContext>  routes_;     // 当前一批(一条命令可含多通道)
    std::string                batchId_;    // 当前任务号
    std::uint32_t              epoch_ = 0;  // 任务代数: 采图单元据此丢弃队列里的旧 Route
    bool                       running_ = false;
    std::recursive_mutex       mtx_;        // 停止(总线线程)与事件(编排线程)互斥

    // —— 判定与观测 ——
    std::map<int, YyCaptureUnit*> captureUnits_;   // 本地通道 -> 采图单元
    YyInferUnit*   inferUnit_ = nullptr;   // 推理单元: IInspector(仿真 Mock/真机 RKNN)
    FrameBlockPool* framePool_ = nullptr;  // 帧池(从推理单元取, 仅用于释放陈旧帧)
    InspectionJudge judge_;                // 判定: 距离匹配/直判/读数换算(无状态纯函数)
    std::unordered_map<std::string, YyCalibration> calibrations_;   // 标定表: key="本地通道:busId"
    std::map<std::string, int> channelMap_;                          // 业务通道 -> 本地通道
    std::string                standardRoot_;                        // standardImg 标签根目录
    std::string                reportToken_;                         // 上报 token(任务级缺省)
    std::size_t reportCount_    = 0;       // 观测: 已产出报告数
    std::size_t processedCount_ = 0;       // 观测: 已判定预置位数
    std::size_t abortedCount_   = 0;       // 观测: 被停止中止的预置位数

    UnitId        id_ = 0;
    RuntimeManager* rt_ = nullptr;
    DeviceManager*  devices_ = nullptr;
    IMessageBus*    bus_ = nullptr;
    StreamService*  stream_ = nullptr;
    DetectUnit*     detect_ = nullptr;
    DeviceControlService* control_ = nullptr;
    StorageUnit*    evStore_ = nullptr;        // 事件落盘单元
    PresetManager      presets_;
    StreamParamManager streamParams_;
    PolicyEngine       policy_;

    // pending 槽：submitTask 只写自己的槽(富结构不入队序列化), 触发消息入队。
    // 注意：这是"一次只跑一个同类任务"的简化，不做 taskId 排队(真机接外部下发时应改成队列)。
    InspectionTask  pending_;                 // 通用巡检任务(富结构触发槽)

    InspPhase  phase_ = InspPhase::IDLE;
    std::size_t alarmCount_ = 0;
};

// ————————————————————————————————————————————————
//  预置位抓拍时序(设备能力之上, 不持有相机实现)
//  goto 经 DeviceControlService 串行下发, snapshot 走 IPresetCamera;
//  清晰度不达标释放帧并重试, 成功帧 refs=1 交给调用方。
// ————————————————————————————————————————————————
class IDeviceControlService;
class IOffsetEstimator;
class PresetCapturer {
public:
    void attach(IPresetCamera* cam, IDeviceControlService* ctl, DeviceId cameraId,
                FrameBlockPool* pool, const HikConfig& cfg,
                IOffsetEstimator* offset = nullptr);
    bool capturePreset(int channel, int presetSn, FrameHandle& out, YyCaptureMeta& meta,
                       const std::string& standardImagePath = std::string());
    bool goHome(int channel);
    std::size_t capturedCount() const { return captured_; }
private:
    IPresetCamera*         cam_ = nullptr;
    IDeviceControlService* ctl_ = nullptr;
    DeviceId               cameraId_ = 0;
    FrameBlockPool*        pool_ = nullptr;
    HikConfig              cfg_;
    IOffsetEstimator*      offset_ = nullptr;
    std::size_t            captured_ = 0;
};

// ————————————————————————————————————————————————
//  永耀采图单元(单线程): 一条 Route 的唯一执行者
//  输入 cmd/yy-run {routeId, channel, presets[{presetSn,busId,name}]} -> 按顺序 goto/驻留/抓图/
//  清晰度重试 -> 每个预置位 post evt/yy-captured{..., ok, metrics} 回编排者 -> 跑完回 1 号位。
//  requestAbort() 由编排者线程直接置位(原子)，本单元在 waypoint 边界退出，不在队列里排队等待。
// ————————————————————————————————————————————————
class YyCaptureUnit final : public WorkerUnitBase {
public:
    UnitId id() const override { return id_; }
    void   attach(DeviceManager* devices, IDeviceControlService* ctl, DeviceId cameraId,
                  FrameBlockPool* pool, const HikConfig& cfg,
                  InspectionOrchestrator* orch,
                  IOffsetEstimator* offset = nullptr);
    void   handleNow(Task& t) override;                 // cmd/yy-run
    void   requestAbort() { abortReq_.store(true); }    // 最新任务覆盖旧任务 / 停止
    void   setEpoch(std::uint32_t e) { epoch_.store(e); } // 任务代数: 队列里更老的 Route 直接丢弃
    std::size_t capturedCount() const { return captured_; }
private:
    void doRun(Json& p);                                // 本单元线程内跑完整条 Route
    UnitId                 id_ = 0;
    InspectionOrchestrator* orch_ = nullptr;            // 事件回流目标
    PresetCapturer         capturer_;                   // 时序实现(goto/驻留/清晰度重试)
    FrameBlockPool*        pool_ = nullptr;             // 同 presetSn 多业务点复用时 retain
    std::atomic<bool>      abortReq_{false};            // 中止请求(跨线程直接置位)
    std::atomic<std::uint32_t> epoch_{0};               // 当前任务代数(旧队列项作废)
    std::size_t            captured_ = 0;               // 观测: 成功采图数
};

// ————————————————————————————————————————————————
//  永耀推理单元(单线程; 真机按 NPU 核数扩线程, 同 DetectUnit 路线)
//  输入 cmd/yy-infer {routeId,presetSn,busId,name,channel,dx,dy} + bytes=FrameHandle
//  -> IInspector 识别(不做平移, 偏移由 judge 扣一次) -> release 帧 -> post evt/yy-recognized 回编排者。
// ————————————————————————————————————————————————
class YyInferUnit final : public WorkerUnitBase {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager& rt) override;           // 输入队列丢弃钩子: 归还被背压丢掉的帧
    void   attach(FrameBlockPool* pool, IInspector* insp, InspectionOrchestrator* orch);
    void   handleNow(Task& t) override;                 // cmd/yy-infer
    FrameBlockPool* pool() const { return pool_; }      // 供编排者释放陈旧帧(停止时在途结果)
private:
    UnitId                 id_ = 0;
    FrameBlockPool*        pool_      = nullptr;        // 帧池(用完 release 归零)
    IInspector*            inspector_ = nullptr;        // 推理实现(仿真 Mock/真机 RKNN)
    InspectionOrchestrator* orch_     = nullptr;        // 事件回流目标
};

// ————————————————————————————————————————————————
//  下层 · 帧预处理 / 后处理(在 StreamService 线程内, 经 HAL 调用 RGA)
// ————————————————————————————————————————————————
class FramePreprocessor final {
public:
    // RGA: 缩放/裁剪/NV12->RGB。成功产出 out(新槽), 失败返回 false。
    bool run(const FrameHandle& in, FrameHandle& out, IPlatformHal* hal, FrameBlockPool& pool);
};
class FramePostprocessor final {
public:
    void annotate(const FrameHandle& frame, const Detection& det);   // 画框/文字(仿真: 标记)
    void slice(const FrameHandle& roi, ByteBuffer& out);             // ROI 切片 -> 字节
};

class IStreamService {
public:
    virtual ~IStreamService() = default;
    virtual bool requestCapture(DeviceId, int frames) = 0;   // 请某设备取 N 帧送检
};
class StreamService final : public WorkerUnitBase, public IStreamService {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;
    bool   requestCapture(DeviceId, int frames) override;    // 投递一个 capture 任务到自身队列
    void   handleNow(Task&) override;                        // 直通/队列共用: 取帧->预处理->送检
    void   attach(IFrameSource* src, FrameBlockPool* pool, IPlatformHal* hal,
                  DetectUnit* detect);                       // 注入帧源/帧池/HAL/下游检测

    std::size_t framesPumped() const { return pumped_; }
private:
    UnitId         id_ = 0;
    IFrameSource*  src_ = nullptr;      // 取帧入口(即相机/NVR 虚拟设备)
    FrameBlockPool* pool_ = nullptr;    // 帧池(引用计数/回收在此)
    IPlatformHal*  hal_ = nullptr;      // RGA/MPP 加速
    DetectUnit*    detect_ = nullptr;   // 下游: 检测单元
    FramePreprocessor pre_;
    FramePostprocessor post_;
    DeviceId       device_ = 0;         // 当前服务的设备(单路演示)
    std::size_t    pumped_ = 0;         // 累计泵出的帧数
};

// ————————————————————————————————————————————————
//  下层 · AI 目标检测(唯一多线程单元; 同 IWorkerUnit 抽象, initThreads=N)
// ————————————————————————————————————————————————
class RknnInferenceEngine final {         // 一个 RKNN 上下文(绑定某个 NPU 核)
public:
    bool load(const std::string& modelPath, int coreId);   // rknn_init, 绑 NPU 核
    bool infer(IPlatformHal* hal, const FrameHandle& in, std::vector<Detection>& out, FrameBlockPool& pool);
    int  core() const { return coreId_; }
private:
    std::string model_;                    // 模型路径(演示仅记录)
    int modelId_ = -1;                     // 句柄化模型 id(仿真)
    int coreId_  = 0;                      // 绑定的 NPU 核号
};

class IObjectDetector {
public:
    virtual ~IObjectDetector() = default;
    virtual void detect(const FrameHandle&, std::vector<Detection>& out) = 0;
};
class DetectUnit final : public WorkerUnitBase, public IObjectDetector {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;              // 探测 NPU 核数; 引擎改按需创建
    int    start() override;                            // 起 profile.thread.initThreads 条常驻线程
    void   detect(const FrameHandle&, std::vector<Detection>&) override;  // 同步单次检测(旁路, 加锁串行)
    void   handleNow(Task&) override;                   // 每线程 lazily 绑一个专属 RKNN 上下文并行消费一帧

    // 注入依赖, 并接线背压丢帧钩子(S-2): 检测输入队列满而静默丢弃某帧时, 自动归还其帧槽,
    //   否则被丢任务持有的引用会永久漏出帧池(池耗尽)。
    void   attach(FrameBlockPool* pool, IPlatformHal* hal, InspectionOrchestrator* orch, DeviceId dev);
    std::size_t detections() const { return detections_.load(); }
private:
    // ★ S-3(RK3588 适配): RKNN context 非线程安全, 多线程共用同一 context 会在 NPU 上串扰/崩溃。
    //   旧实现用固定 engines_ 数组 + nextEngine_%size(), 一旦真实工作线程数 > 数组长度,
    //   就有两个线程摸到同一个 context。改为用户线程首次进 handleNow 时 lazily new 一个专属
    //   engine(thread_local), 引擎数天然 == 活跃线程数, 永不共享; 核号用原子游标对 coreCount_ 取模
    //   轮询分配(线程数可多于核数, 多余线程时分复用同一核, 但仍各持独立 context)。
    UnitId         id_ = 0;
    FrameBlockPool* pool_ = nullptr;
    IPlatformHal*   hal_  = nullptr;
    InspectionOrchestrator* orch_ = nullptr;   // 结果回流目标(向编排者投递)
    DeviceId        device_ = 0;                // 结果归属设备
    std::string     modelPath_ = "models/yolo.rknn";   // 模型路径(演示; 每个 lazily 引擎都 load 它)
    int             coreCount_ = 1;             // SoC NPU 核数(RK3588=3/RK3568=1), init 时向 HAL 探测
    std::atomic<std::size_t> coreCursor_{0};    // 线程首绑 engine 时的核号轮询游标
    std::mutex               bypassMtx_;        // 串行化 detect() 旁路同步检测(非流水线)
    std::unique_ptr<RknnInferenceEngine> bypass_;   // 仅供 detect() 用的独立上下文
    std::atomic<std::size_t> detections_{0};    // 累计检测数
};

// ————————————————————————————————————————————————
//  下层 · 设备控制服务(单线程单元; 读传感器/控执行器经 DeviceManager 取 IDevice)
//  写类指令经本单元串行化(commandQueue_), 防并发对同一设备的竞态下发。
// ————————————————————————————————————————————————
class IDeviceControlService {
public:
    virtual ~IDeviceControlService() = default;
    virtual int readSensor(DeviceId, MetricsSnapshot&) = 0;
    virtual int control(DeviceId, const std::string& action, double pan, double tilt, double zoom) = 0;
    virtual int control(DeviceId, const std::string& action, JsonPtr args) = 0;  // 原样透传 IDevice::control
};
class DeviceControlService final : public WorkerUnitBase, public IDeviceControlService {
public:
    UnitId id() const override { return id_; }
    void   init(RuntimeManager&) override;
    int    readSensor(DeviceId, MetricsSnapshot&) override;    // 从设备无锁快照读
    int    control(DeviceId, const std::string& action, double pan, double tilt, double zoom) override;
    int    control(DeviceId, const std::string& action, JsonPtr args) override;
    void   handleNow(Task&) override;                          // 消费串行化下来的控制指令
    void   attach(DeviceManager* dev) { devices_ = dev; }
private:
    UnitId         id_ = 0;
    DeviceManager* devices_ = nullptr;   // 虚拟设备注册表(取 IDevice)
};

} // namespace iotbox

#endif // IOTBOX_BUSINESS_H
