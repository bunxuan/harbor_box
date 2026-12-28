// report_unit.h — 报告处理与图片上传两个独立单元
//
// 职责边界（与 Orchestrator 解耦）：
//   ReportUnit   : 一次处理"一帧 + 该帧下全部业务点"的已判定结果：配图(一帧只解码一次)、
//                  报告组装(JSON)、平台报告发布到 MessageBus/L1 egress；图片上传请求交给 UploadWorker。
//                  不读标定表、不读阈值、不持有路线/任务状态，只消费值快照 ReportRequest。
//   UploadWorker : 图片上传后台服务（有界条数+字节队列 + 单线程），只认 core 的 IImageUploader；
//                  负责异步网络调用、失败计数与停机收口。
//
// 两条出口严格分开：
//   平台报告 JSON（含 base64） -> IMessageBus(kEvtInspectionReport) -> 装配根 -> PresentationLayer egress
//   抓图/silent JPEG          -> UploadWorker -> IImageUploader
#ifndef IOTBOX_REPORT_UNIT_H
#define IOTBOX_REPORT_UNIT_H

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "iotbox/business/inspection_judge.h"   // YyJudgeResult / assembleYyReport
#include "iotbox/core/egress.h"                 // IImageUploader / ImageUploadRequest
#include "iotbox/core/messaging.h"              // IMessageBus
#include "iotbox/core/runtime.h"                // TypedUnitBase / RuntimeManager
#include "iotbox/driver/driver.h"               // FrameLease / FrameBlockPool

namespace iotbox {

// ==================================================================
//  报告配图接口（实现在 vision 层用 OpenCV；核心库不依赖 OpenCV）
// ==================================================================
struct ReportImageBox {
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    std::string text;
};

class IReportImageEncoder {
public:
    virtual ~IReportImageEncoder() = default;
    // 批量配图：同一帧只解码一次。
    //   needPlain=true 时 plainOut 为整帧无框原图（所有无框点/截图点共用这一份 base64）；
    //   boxes 每个元素都是一次命中画框：实现必须在独立 clone 的图上绘制，绝不改共享原图；
    //   boxedOut 与 boxes 等长，逐项输出各自画框后的 base64。
    //   返回 false 表示至少一项编码失败（失败项输出空串，报告回落占位图）。
    virtual bool encodeBatch(const FrameHandle& frame, FrameBlockPool& pool,
                             bool needPlain,
                             const std::vector<ReportImageBox>& boxes,
                             std::string& plainOut,
                             std::vector<std::string>& boxedOut) = 0;
};

// ==================================================================
//  ReportRequest：值拷贝的任务/业务点元数据 + 帧所有权 + 已决策点表
//   - 禁止放 RouteContext& / 标定引用：换批/停止清空 routes_ 后请求仍必须完整可用。
//   - frame 通过 FrameLease 转移所有权；ReportUnit 在配图/拷贝完成后尽早 reset 归还帧槽。
// ==================================================================
struct ReportMeta {
    std::string taskName;
    std::string sipId;
    std::string channel;            // 平台业务通道号(报告 camera_channel)
    int         localChannel = 0;   // 本地通道号(图片上传 channel)
    int         presetSn = 0;       // 设备预置位号(图片上传 preset_sn / 报告 preset_id)
    int         totalPoints = 0;    // 该路线业务点总数(preset_total)
    std::string alarmUpload;        // 平台报告地址
    std::string token;              // 平台报告鉴权 token
    std::string imageUploadUrl;     // 抓图归档地址(inspection/upload)
    std::string silentUploadUrl;    // 静默检测服务地址(silent/upload)
};

struct ReportPointVerdict {
    int         busId = 0;
    std::string name;
    int         calType = 0;
    YyJudgeResult verdict;              // 业务判定结果(阈值分流已在 Orchestrator 完成)
    bool        toPlatform = false;     // 是否上报永耀平台
    int         platformSeq = 0;        // 报告里的 preset_task_success 序号(提交时快照)
    bool        toOurs = false;         // 是否上传静默检测服务
    std::string silentText;             // silent result_text(非空才允许上传)
};

struct ReportRequest {
    ReportMeta meta;
    FrameLease frame;                   // 单拥有者帧所有权
    std::vector<ReportPointVerdict> points;
    bool uploadOriginal = false;        // 是否把原图上传到 meta.imageUploadUrl(抓图/采集线)
    bool captureOnly = false;           // true = 采集线: 只传图，不发平台报告
};

// ==================================================================
//  UploadWorker：有界图片上传队列 + 单后台线程
//   - 队列按条数(默认 64)+总字节(默认 16MiB)双封顶；满/单条超预算直接拒绝并计 dropped。
//   - JPEG 字节由请求 ownedJpeg 持有，上传线程不接触帧池。
//   - start 幂等且可由 submit 懒启动；stop 取消未发队列项并 join 在途上传；stop 后不可重启。
// ==================================================================
class UploadWorker final : public IMetricsSource {
public:
    static constexpr std::size_t kDefaultQueueCap = 64;
    static constexpr std::size_t kDefaultQueueBytes = 16u * 1024u * 1024u;

    UploadWorker();
    ~UploadWorker() override;
    UploadWorker(const UploadWorker&) = delete;
    UploadWorker& operator=(const UploadWorker&) = delete;

    void setUploader(IImageUploader* uploader) { uploader_ = uploader; }
    void setLimits(std::size_t maxCount, std::size_t maxBytes);

    bool start();
    void stop();
    bool submit(ImageUploadRequest&& req);
    UnitMetrics metrics() const override;          // 队列(条数/字节/等待) + uploader 调用耗时

    std::size_t queuedCount() const { return queued_.load(); }
    std::size_t successCount() const { return ok_.load(); }
    std::size_t failureCount() const { return failed_.load(); }
    std::size_t droppedCount() const { return dropped_.load(); }
    std::size_t queuedBytes() const;
    bool waitIdle(int timeoutMs);

private:
    bool startLocked();
    void loop();

    struct PendingUpload {
        ImageUploadRequest req;
        std::chrono::steady_clock::time_point enqueuedAt;
    };

    IImageUploader* uploader_ = nullptr;
    mutable std::mutex lifeMtx_;                  // 串行化 start/stop/submit 生命周期
    mutable std::mutex mtx_;                      // 保护队列/运行状态/队列计数
    std::condition_variable cv_;
    std::deque<PendingUpload> q_;
    std::size_t bytes_ = 0;
    std::size_t maxCount_ = kDefaultQueueCap;
    std::size_t maxBytes_ = kDefaultQueueBytes;
    bool started_ = false;
    bool running_ = false;
    bool stopped_ = false;
    bool active_ = false;
    std::thread th_;

    std::atomic<std::size_t> queued_{0};
    std::atomic<std::size_t> ok_{0};
    std::atomic<std::size_t> failed_{0};
    std::atomic<std::size_t> dropped_{0};         // rejected + cancelled 合计(兼容旧统计)

    // 队列统计(均在 mtx_ 下读写)；uploadStats_ 为原子累加，可由 metrics() 跨线程快照。
    std::size_t   peak_ = 0;
    std::uint64_t accepted_ = 0;
    std::uint64_t rejected_ = 0;
    std::uint64_t cancelled_ = 0;
    std::uint64_t dequeued_ = 0;
    std::uint64_t waitTotalUs_ = 0;
    std::uint64_t waitMaxUs_ = 0;
    UnitRunStats  uploadStats_;
};

// ==================================================================
//  ReportUnit：单线程报告处理单元（TypedUnitBase<ReportRequest>）
// ==================================================================
class ReportUnit final : public TypedUnitBase<ReportRequest> {
public:
    ReportUnit();
    ~ReportUnit() override;

    void init(RuntimeManager& rt);                  // 建队列并注册丢弃钩子(归还残留帧)
    int  start();                                   // 懒启动；返回 1=已运行，0=失败/已停止
    void stop() override;                           // 停线程后排空队列: 取消未处理请求并归还帧
    bool submit(ReportRequest&& req);               // 入有界队列；失败时释放请求帧并返回 false

    void attachBus(IMessageBus* bus) { bus_ = bus; }
    void attachUploadWorker(UploadWorker* worker) { uploadWorker_ = worker; }
    void setImageEncoder(IReportImageEncoder* encoder) { imageEncoder_ = encoder; }

    // 观测：请求/报告生成/编码失败/图片上传请求交接
    std::size_t requestsQueued() const { return requestsQueued_.load(); }
    std::size_t requestsProcessed() const { return requestsProcessed_.load(); }
    std::size_t requestsDropped() const { return requestsDropped_.load(); }
    std::size_t pendingCount() const { return pending_.load(); }
    std::size_t reportsGenerated() const { return reportsGenerated_.load(); }
    std::size_t encodeFailed() const { return encodeFailed_.load(); }
    std::size_t uploadRequestsQueued() const { return uploadRequestsQueued_.load(); }
    std::size_t uploadRequestsRejected() const { return uploadRequestsRejected_.load(); }
    UnitMetrics metrics() const override;          // handleNow 指标 + encode/copy-jpeg/report/upload 阶段
    bool waitIdle(int timeoutMs);

private:
    void handleNow(ReportRequest& req) override;
    void process(ReportRequest& req);
    void drainInputQueue();
    void finishOnePending();
    void notifyIdle();

    IMessageBus* bus_ = nullptr;
    IReportImageEncoder* imageEncoder_ = nullptr;
    UploadWorker* uploadWorker_ = nullptr;

    mutable std::mutex lifeMtx_;                  // 串行化 start/stop/submit
    bool started_ = false;
    bool stopped_ = false;

    mutable std::mutex idleMtx_;
    std::condition_variable idleCv_;
    std::atomic<std::size_t> pending_{0};         // 队列内 + 处理中请求总数

    std::atomic<std::size_t> requestsQueued_{0};
    std::atomic<std::size_t> requestsProcessed_{0};
    std::atomic<std::size_t> requestsDropped_{0};
    std::atomic<std::size_t> reportsGenerated_{0};
    std::atomic<std::size_t> encodeFailed_{0};
    std::atomic<std::size_t> uploadRequestsQueued_{0};
    std::atomic<std::size_t> uploadRequestsRejected_{0};

    // 第二步细分观测：encode=encodeBatch；copy-jpeg=原图拷贝；report=平台报告组装+发布；upload=上传入队。
    enum StageIndex : std::size_t { kStageEncode = 0, kStageCopyJpeg, kStageReport, kStageUpload };
    StageStats stages_{"encode", "copy-jpeg", "report", "upload"};
};

} // namespace iotbox

#endif // IOTBOX_REPORT_UNIT_H