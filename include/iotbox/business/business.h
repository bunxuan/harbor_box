// business.h — L2 业务层。上层=编排者(只发号施令); 下层=设备控制服务; 巡检各单元见 inspection/。
//
// 各服务封成 IWorkerUnit：线程数在装配期由画像定死。
// 策略与机制分离：InspectionOrchestrator 只决定"做什么"(走到哪、看哪、何时判定),
//   DeviceControlService 与各 IDevice 只负责"怎么做"。
//
// 帧的跨单元流转：Task(Message) 里只带 8 字节 FrameHandle；帧本体始终在 L3 帧池。
//   引用纪律(demo 采用): 生产者 grab(refs=1) -> retain 后入队再 release 本地句柄
//   (refs 仍=1, 交给队列的消费者) -> 消费者用完 release(refs=0 回池)。
//   多消费者共享同一帧则各自 retain/release(见《交互下钻设计.md》§1)。
#ifndef IOTBOX_BUSINESS_H
#define IOTBOX_BUSINESS_H

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "iotbox/core/common.h"
#include "iotbox/core/queues.h"
#include "iotbox/core/runtime.h"
#include "iotbox/driver/driver.h"
#include "iotbox/core/egress.h"      // IImageUploader: 传图能力
#include "iotbox/core/messaging.h"   // IMessageBus: 业务只依赖"投递能力", 不依赖 presentation
#include "iotbox/business/inspection_judge.h"   // 巡检判定/推理接口(仅依赖 driver/json)
#include "iotbox/business/inspection_flow.h"    // 检查业务强类型契约(任务模型 + 单元间消息)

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
};
struct Waypoint { DeviceId deviceId = 0; std::string presetId; int dwellMs = 3000; int frames = 3;
                  JsonPtr focusParams; };                  // 巡检路径中的一个驻留点
struct Route    { std::string id; std::vector<Waypoint> waypoints; };  // 一条巡检路线
struct InspectionTask {
    Route route;
    std::string schedule;              // cron 或触发条件
    std::vector<DeviceId> cameraSet;   // 本次涉及的相机
    JsonPtr alarmPolicy;               // 本次采用的告警策略
};

// 巡检执行的阶段(编排状态机的状态)
enum class InspPhase { IDLE, MOVING, CAPTURING, DETECTING, DONE };

// 一致进度快照：主线程/入口用它判断进度与等待超时，不再分别多次加锁读散字段。
struct InspectionProgress {
    InspPhase   phase = InspPhase::IDLE;
    std::size_t total = 0;       // 当前批次业务点总数
    std::size_t judged = 0;      // 当前批次已判/已截图点数
    std::size_t skipped = 0;     // 当前批次采图失败/推理失败/队列拒绝跳过点数
    std::size_t processed = 0;   // 累计已处理点数
    std::size_t reports = 0;     // 累计平台报告数
    std::size_t aborted = 0;     // 累计中止点数
};

// 前向声明: InspectionOrchestrator 用指针持有控制服务/永耀单元, 而它们在文件后半才定义。
// 不加这一行, GCC 会把它们当成未声明类型(int*)。
class DeviceControlService;
class YyCaptureUnit;
class YyInferUnit;
class IReportImageEncoder;   // 定义在下方(纯接口), 编排者只持指针
class IClarityEstimator;

// ————————————————————————————————————————————————
//  上层 · 编排者(单线程 actor)
//  cmd/inspection(带 tasks[]) -> parseInspectionBatch -> beginBatch(强类型批次) -> 折成 Route
//  -> 令采图单元逐点拍 -> 令推理单元识别 -> 判定 -> 上报 (全程事件回流驱动, 不阻塞)
//  内部收件箱是强类型 variant(命令 + 采图/识别回流)，不再走 JSON + topic。
// ————————————————————————————————————————————————
class InspectionOrchestrator final : public TypedUnitBase<OrchMessage> {
public:
    InspectionOrchestrator();
    ~InspectionOrchestrator() override;
    UnitId id() const { return id_; }
    void   init(RuntimeManager& rt);                      // 建输入队列(丢弃识别事件时归还帧)
    void   start();                                       // 起收件箱线程 + 异步图片上传线程
    void   stop();                                        // 停止并排空收件箱/上传线程
    void   handleNow(OrchMessage& m);                     // 总线命令 / 采图回流 / 识别回流
    void   submit(const Message& m);                      // 总线订阅适配: Message -> CommandMsg 入队

    // 装配期依赖注入(显式布线, 便于阅读依赖方向)
    void attach(RuntimeManager& rt, DeviceManager* dev, IMessageBus* bus,
                DeviceControlService* control);

    // —— 归一 JSON -> 强类型业务模型(纯结构校验, 不依赖标定表; 解析不过返回 false) ——
    //   容错口径与旧实现一致: 个别 task/preset 字段无效只告警跳过该项, 不丢弃整批。
    static bool parseInspectionBatch(const Json& json, InspectionBatch& out);
    static bool parseSnapshotBatch(const Json& json, SnapshotBatch& out);

    // —— 巡检任务: 编排者只做"发号令+判定+上报", 采图/推理各是一个独立单元 ——
    // 单通道用法(演示/测试) + 多通道用法(每通道一个采图单元，各自独占线程)都支持。
    void attachInspectionUnits(YyCaptureUnit* cap, YyInferUnit* inf);
    void attachInspectionUnits(const std::vector<YyCaptureUnit*>& caps, YyInferUnit* inf);
    // 显式按本地通道号绑定采图单元；单通道 --channel 2/3 时不能再靠数组下标猜通道。
    void attachInspectionUnits(const std::map<int, YyCaptureUnit*>& caps, YyInferUnit* inf);
    void setCalibration(int channel, int busId, const YyCalibration& cal);
    void setStandardRoot(const std::string& root) { standardRoot_ = root; }
    void setChannelMap(const std::string& businessChannel, int localChannel);  // camera.json 映射
    void setReportToken(const std::string& t) { reportToken_ = t; }
    void setImageEncoder(IReportImageEncoder* e) { imageEncoder_ = e; }        // 报告配图(可空)
    // 当前推理实现支持的标定类型位(bit n = type n)；默认全支持，装配根接 inspector 能力后覆盖。
    void setSupportedTypes(unsigned mask) { supportedTypes_ = mask; }
    unsigned supportedTypes() const { return supportedTypes_; }
    // Snapshot 抓图上传(可空: 空则只出报告不传图)
    void setImageUploader(IImageUploader* u) { uploader_ = u; }
    // 两个上传口的默认地址(config.json)；任务里的 upload_url 优先
    void setUploadDefaults(const std::string& inspectionUrl, const std::string& silentUrl) {
        snapshotUploadUrl_ = inspectionUrl;
        silentUploadUrl_   = silentUrl;
    }
    // 静默检测双阈值(config.json): low = 传给我们的检测服务, high = 照常上报永耀。
    //   检出(detected): 两个条件各自独立判断, 都取 >=, 默认 0.1 / 0.6；未检出/未匹配不参与阈值, 照旧只报永耀。
    void setConfidenceThresholds(float low, float high) {
        confidenceLow_  = low;
        confidenceHigh_ = high;
    }
    void requestStop();                                   // cmd/inspection-stop 直通置位(低延迟)
    // 主线程/外部会轮询状态；与编排线程写入共用 mtx_，避免 C++ 数据竞争。
    InspectionProgress progress() const;
    std::size_t reportCount()    const { std::lock_guard<std::recursive_mutex> g(mtx_); return reportCount_; }
    std::size_t processedCount() const { std::lock_guard<std::recursive_mutex> g(mtx_); return processedCount_; }
    std::size_t abortedCount()   const { std::lock_guard<std::recursive_mutex> g(mtx_); return abortedCount_; }
    InspPhase phase() const { std::lock_guard<std::recursive_mutex> g(mtx_); return phase_; }

    // 队列拒绝/丢弃事件时的收口入口：单元在 post 失败时调用；编排者输入队列的
    //   discard hook 在 DISCARD_OLDEST 淘汰旧事件时调用。避免 route 永远等不到 judged/skipped。
    void onCapturedDropped(const std::string& routeId, int presetSn);
    void onRecognizedDropped(const std::string& routeId, int presetSn);
    void onRouteDropped(const std::string& routeId);

    // 异步图片上传观测
    std::size_t uploadQueuedCount()   const { return uploadQueued_.load(); }
    std::size_t uploadSuccessCount()  const { return uploadOk_.load(); }
    std::size_t uploadFailureCount()  const { return uploadFailed_.load(); }
    std::size_t uploadDroppedCount()  const { return uploadDropped_.load(); }
    std::size_t uploadQueuedBytes()   const { std::lock_guard<std::mutex> g(uploadMtx_); return uploadBytes_; }
    bool waitUploadsIdle(int timeoutMs);                  // 等队列清空且无在途上传（超时返回 false）
private:
    struct ChannelRoute;                                   // 前向声明(方法签名先引用)
    struct RouteContext;

    // —— 巡检任务: Route 驱动(一次投整条路线, 采图单元按 waypoint 顺序执行) ——
    //   采图不再"一步一乒乓": 编排者投一条路线即返回, 事件只用于判定/计数/上报。
    void beginBatch(const InspectionBatch& batch);        // 强类型批次 -> N 条 ChannelRoute 并下发
    bool dispatchRoute(ChannelRoute& r);                  // 按 localChannel 投给对应采图单元
    void onCaptured(CapturedEvent& ev);                   // 收到帧 -> 投推理; 失败则计 skipped
    void onRecognized(RecognizedEvent& ev);               // 收到识别 -> 判定 -> 上报 -> 计数
    void markDone(const std::string& routeId);            // 该 route 的 judged+skipped 到齐?
    void abortRoutes();                                   // 停止/换批: 递增 monotonic epoch 并清路线
    void requestStopUpTo(std::uint64_t seq);              // 停止屏障: 忽略 <= seq 的未执行开始命令
    void skipPresetLocked(RouteContext* st, int presetSn, const char* reason);
    void drainInputQueue();                               // 停机后清收件箱并归还残留帧
    void startUploadWorker();
    void stopUploadWorker();
    void uploadLoop();
    bool enqueueImageUpload(ImageUploadRequest&& req);

    // —— 任务状态(固化快照, 运行期不再读 payload) ——
    // 两级结构: 物理预置位(要转台/抓图/ECC/推理各一次) -> 其下的业务算法点(逐点判定+上报)。
    // 这层归并在编排者做, 与任务里的下发顺序无关; 采图单元只照 presets 顺序执行。
    struct ChannelRoute {
        std::string taskId;         // 一条命令的任务号(message_id#通道#task_name), 用于作废在途结果
        std::string taskName, sipId, channel, alarmUpload;
        int         localChannel = 1;
        std::vector<InspectionPreset> presets;
        std::size_t pointTotal = 0; // 本通道业务点总数(上报 success/total 的分母)
        // —— 图片采集专用(/snapshot_task_config) ——
        std::string imageUpload;    // 图片出口 URL; 空 = 回落到 config 的 snapshot_upload_url
        bool        captureOnly = false;     // true = 只传图, 不出判定报告(采集线)
    };
    struct RouteContext {
        ChannelRoute route;
        std::size_t judged  = 0;    // 已判定/已上报
        std::size_t skipped = 0;    // 采图失败/无标定
        bool        done    = false;
    };

    // 按 presetSn 取回本单元自己的点表: 事件里不再透传 points, 判定侧从这里取。
    static const InspectionPreset* findPreset(const ChannelRoute& route, int presetSn);

    // 截图点(InspectionPoint::snapshotOnly)的上报收口: 不判定、不出框, 只挂整帧原图。
    //   plainB64 由调用方编一次后共用(同一预置位多个点不重复编码)。
    void emitSnapshotPoint(RouteContext& st, int sn, const InspectionPoint& pt,
                           const std::string& plainB64, bool uploaded);

    // 把一个预置位的整帧 JPEG 传到检测服务(inspection/upload, Snapshot 专用); 无 uploader 时是空操作。
    // 返回是否真正 2xx 上传成功：传图不参与判定，只用于日志准确表达结果。
    // url: 出口地址(任务级优先, 已由调用方回落成 config 默认); 空 = 不发。
    bool uploadSnapshotFrame(const FrameHandle& fh, int channel, int presetSn,
                             const std::string& url);

    // 静默检测结果上传(silent/upload): 判定置信度落在 [low, ...) 的结果传给我们自己的检测服务,
    //   带原图 + result_text + confidence。出口固定用 config 的 silent_upload_url。
    void uploadSilentResult(const FrameHandle& fh, int channel, int presetSn,
                            const std::string& resultText, float confidence);

    // 图片采集(/snapshot_task_config)：固定拍"全部摄像头 × 各自全部预置位"（预置位表取标定里的
    //   distinct presetSn），每个预置位一个截图点；只传图、不出判定报告；忙时直接丢弃。
    void beginSnapshotBatch(const SnapshotBatch& batch);

    // 一条平台 task -> 一条路线(按标定表展开点位; 通道须在 camera.json 映射里, 否则告警跳过)。
    //   nullopt = 这条 task 在当前标定/映射下没有可跑的点, 由 beginBatch 跳过。
    std::optional<ChannelRoute> buildRoute(const InspectionTaskSpec& task);

    // 新协议: "预置位 + 算法" -> 该位要转到的号、要判的点(都从标定表算, 不看报文点表)
    static std::string standardImageOf(int localChannel, int sn,
                                       const std::unordered_map<std::string, YyCalibration>& cals,
                                       const std::string& root);
    static std::vector<InspectionPoint> pointsOfPreset(int localChannel, int sn, unsigned mask,
                                                       const std::string& presetName,
                                                       const std::unordered_map<std::string, YyCalibration>& cals,
                                                       unsigned supportedTypes = 0xFFFFFFFFu);

    std::vector<RouteContext>  routes_;     // 当前一批(一条命令可含多通道)
    std::string                batchId_;    // 当前任务号
    std::uint32_t              epoch_ = 0;  // 任务代数: 采图单元据此丢弃队列里的旧 Route
    bool                       running_ = false;
    mutable std::recursive_mutex mtx_;      // 停止(总线线程)与事件(编排线程)互斥；状态读取也加锁
    std::atomic<std::uint64_t> submitSeq_{0};    // submit() 单调序号
    std::atomic<std::uint64_t> stopBarrier_{0};  // stop 之前提交的开始命令不得再执行

    // —— 判定与观测 ——
    std::map<int, YyCaptureUnit*> captureUnits_;   // 本地通道 -> 采图单元
    YyInferUnit*   inferUnit_ = nullptr;   // 推理单元: IInspector(仿真 Mock/真机 RKNN)
    FrameBlockPool* framePool_ = nullptr;  // 帧池(从推理单元取, 仅用于释放陈旧帧)
    InspectionJudge judge_;                // 判定: 距离匹配/直判/读数换算(无状态纯函数)
    IReportImageEncoder* imageEncoder_ = nullptr;   // 报告配图: 空则 image 回落占位串
    IImageUploader*      uploader_ = nullptr;       // Snapshot 抓图上传: 空则只出报告不传图
    std::string          snapshotUploadUrl_;        // 采集默认出口(任务 upload_url 优先)
    std::string          silentUploadUrl_;          // 静默检测出口(/silent/upload)
    float                confidenceLow_  = 0.1f;    // >= 低阈值: 传给我们的检测服务
    float                confidenceHigh_ = 0.6f;    // >= 高阈值: 照常上报永耀
    std::unordered_map<std::string, YyCalibration> calibrations_;   // 标定表: key="本地通道:busId"
    std::map<std::string, int> channelMap_;                          // 业务通道 -> 本地通道
    std::string                standardRoot_;                        // standardImg 标签根目录
    std::string                reportToken_;                         // 上报 token(任务级缺省)
    mutable unsigned           supportedTypes_ = 0xFFFFFFFFu;        // bit n = 推理支持的标定 type n
    std::size_t reportCount_    = 0;       // 观测: 已产出报告数
    std::size_t processedCount_ = 0;       // 观测: 已判定预置位数
    std::size_t abortedCount_   = 0;       // 观测: 被停止中止的预置位数

    // —— 异步图片上传：有界队列(条数+总字节) + 单后台 worker；JPEG 归请求自有 ——
    mutable std::mutex              uploadMtx_;
    std::condition_variable       uploadCv_;
    std::deque<ImageUploadRequest> uploadQ_;
    std::size_t                   uploadBytes_ = 0;
    bool                          uploadRunning_ = false;
    bool                          uploadActive_ = false;
    bool                          uploadStopped_ = false;
    std::thread                   uploadTh_;
    std::atomic<std::size_t>      uploadQueued_{0};
    std::atomic<std::size_t>      uploadOk_{0};
    std::atomic<std::size_t>      uploadFailed_{0};
    std::atomic<std::size_t>      uploadDropped_{0};

    UnitId        id_ = 0;
    RuntimeManager* rt_ = nullptr;
    DeviceManager*  devices_ = nullptr;
    IMessageBus*    bus_ = nullptr;
    DeviceControlService* control_ = nullptr;

    InspPhase  phase_ = InspPhase::IDLE;
};

// ————————————————————————————————————————————————
//  图像质量 / 报告配图 的可插拔接口(纯接口, 实现在 vision 层用 OpenCV)
//  放在业务头里是为了让 iotbox 核心库不依赖 OpenCV: 没有实现时清晰度沿用设备给的
//  meta.clarity、报告 image 回落占位串, 链路照跑。
// ————————————————————————————————————————————————
class IClarityEstimator {                          // 清晰度: 灰度中心裁剪 -> Laplacian 方差
public:
    virtual ~IClarityEstimator() = default;
    virtual bool estimate(const FrameHandle& frame, FrameBlockPool& pool, float& score) = 0;
};
class IReportImageEncoder {                        // 报告配图: 整帧(可画框+文案) -> JPEG q85 -> base64
public:
    virtual ~IReportImageEncoder() = default;
    virtual bool encode(const FrameHandle& frame, FrameBlockPool& pool,
                        bool hasBox, float x1, float y1, float x2, float y2,
                        const std::string& text, std::string& outBase64) = 0;
};

// 一次抓拍的完整结果: 替代"FrameHandle& out + YyCaptureMeta& meta"两个出参,
//   调用点只接一个返回值; ok 时 frame 的 refs=1, 由调用方移交或 release。
struct CaptureOutcome {
    bool          ok = false;
    FrameHandle   frame;                    // 成功帧(ok=false 时为默认空句柄)
    YyCaptureMeta meta;                     // clarity / attempts / dx / dy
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
                IOffsetEstimator* offset = nullptr,
                IClarityEstimator* clarity = nullptr);
    CaptureOutcome capturePreset(int channel, int presetSn,
                                 const std::string& standardImagePath = std::string(),
                                 const std::function<bool()>& cancelled = {});
    bool goHome(int channel);
    std::size_t capturedCount() const { return captured_; }
private:
    IPresetCamera*         cam_ = nullptr;
    IDeviceControlService* ctl_ = nullptr;
    DeviceId               cameraId_ = 0;
    FrameBlockPool*        pool_ = nullptr;
    HikConfig              cfg_;
    IOffsetEstimator*      offset_ = nullptr;
    IClarityEstimator*     clarity_ = nullptr;
    std::size_t            captured_ = 0;
};

// ————————————————————————————————————————————————
//  永耀采图单元(单线程): 一条路线的唯一执行者
//  输入 RunRequest{epoch, routeId, channel, presets[]}(强类型队列)
//  -> 逐物理位 goto/驻留/抓图/清晰度重试/ECC -> 每个物理位 post 一条 CapturedEvent 回编排者
//     (该位下的业务点由编排者逐点判定) -> 跑完回 1 号位。
//  requestStop/换任务由编排者递增 epoch 并 setEpoch(新值) 完成取消；本单元在 waypoint、
//  驻留切片、抓图重试边界检查 epoch，并同时检查 running_，不再有 abort 标志与清零竞态。
// ————————————————————————————————————————————————
class YyCaptureUnit final : public TypedUnitBase<RunRequest> {
public:
    UnitId id() const { return id_; }
    void   init(RuntimeManager& rt);                    // 输入队列丢弃旧 Route 时通知编排者收口
    void   attach(DeviceManager* devices, IDeviceControlService* ctl, DeviceId cameraId,
                  FrameBlockPool* pool, const HikConfig& cfg,
                  InspectionOrchestrator* orch,
                  IOffsetEstimator* offset = nullptr,
                  IClarityEstimator* clarity = nullptr);
    void   handleNow(RunRequest& req) override;         // 一条路线
    void   requestAbort() { epoch_.fetch_add(1); }      // 独立取消: 推进代数使当前路线失效
    void   setEpoch(std::uint32_t e) { epoch_.store(e); } // 任务代数: 队列里更老的 Route 直接丢弃
    void   stop();                                      // 停线程并清空残留 RunRequest（无帧资源）
    std::size_t capturedCount() const { return captured_; }
private:
    void doRun(const RunRequest& req);                  // 本单元线程内跑完整条路线
    UnitId                 id_ = 0;
    InspectionOrchestrator* orch_ = nullptr;            // 事件回流目标
    PresetCapturer         capturer_;                   // 时序实现(goto/驻留/清晰度重试)
    FrameBlockPool*        pool_ = nullptr;             // 同 presetSn 多业务点复用时 retain
    std::atomic<std::uint32_t> epoch_{0};               // 当前任务代数(旧队列项作废)
    std::size_t            captured_ = 0;               // 观测: 成功采图数
};

// ————————————————————————————————————————————————
//  永耀推理单元(单线程; 真机按 NPU 核数扩线程, 同 DetectUnit 路线)
//  输入 InferRequest{routeId, presetSn, channel, dx, dy, frame}(强类型队列)
//  -> IInspector 识别一次(不做平移, 偏移由 judge 扣一次) -> post RecognizedEvent 回编排者,
//     帧句柄随事件转交(报告要画框出图), 由编排者判完全部业务点后 release。
// ————————————————————————————————————————————————
class YyInferUnit final : public TypedUnitBase<InferRequest> {
public:
    UnitId id() const { return id_; }
    void   init(RuntimeManager& rt);                    // 输入队列丢弃钩子: 归还被背压丢掉的帧
    void   attach(FrameBlockPool* pool, IInspector* insp, InspectionOrchestrator* orch);
    void   handleNow(InferRequest& req) override;       // 一次识别请求
    void   stop();                                      // 停线程并归还队列中残留 InferRequest 的帧
    FrameBlockPool* pool() const { return pool_; }      // 供编排者释放陈旧帧(停止时在途结果)
private:
    UnitId                 id_ = 0;
    FrameBlockPool*        pool_      = nullptr;        // 帧池(用完 release 归零)
    IInspector*            inspector_ = nullptr;        // 推理实现(仿真 Mock/真机 RKNN)
    InspectionOrchestrator* orch_     = nullptr;        // 事件回流目标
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
