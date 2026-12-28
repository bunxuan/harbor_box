// report_unit.cpp — ReportUnit：一帧全部业务点一次处理（解码一次/配图/组报告/交接上传）
#include "iotbox/business/report_unit.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"

#include <chrono>
#include <ctime>
#include <exception>
#include <string>
#include <utility>

namespace iotbox {
namespace {

// 取一帧 JPEG 的原始字节 + 抓图时刻；ReportUnit 只拷贝一次，之后多条上传请求共享同一份 ownedJpeg。
bool copyFrameJpeg(FrameLease& frame,
                   std::shared_ptr<const std::vector<std::uint8_t>>& outJpeg,
                   std::string& captureTime) {
    if (!frame || !frame.pool()) return false;
    FrameMeta fm;
    if (!frame.pool()->getMeta(frame.handle(), fm) || fm.bytesUsed == 0) return false;
    const void* p = frame.pool()->map(frame.handle());
    if (!p) return false;

    auto buf = std::make_shared<std::vector<std::uint8_t>>();
    buf->assign(static_cast<const std::uint8_t*>(p),
                static_cast<const std::uint8_t*>(p) + fm.bytesUsed);
    outJpeg = buf;

    const std::time_t sec = static_cast<std::time_t>(fm.tsMs / 1000);
    std::tm tmv{};
#ifdef _WIN32
    localtime_s(&tmv, &sec);
#else
    localtime_r(&sec, &tmv);
#endif
    char ts[32] = {0};
    std::strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tmv);
    captureTime = ts;
    return true;
}

} // namespace

// ==================================================================
//  ReportUnit
// ==================================================================
ReportUnit::ReportUnit() = default;
ReportUnit::~ReportUnit() { stop(); }

void ReportUnit::init(RuntimeManager& rt) {
    TypedUnitBase<ReportRequest>::init(rt);
    if (input_) {
        input_->setDiscardHook([this](ReportRequest& req) {
            req.frame.reset();
            auto prev = pending_.fetch_sub(1);
            (void)prev;
            requestsDropped_.fetch_add(1);
            logx::warn("", "[report] input queue discarded a request (pending=%zu)",
                       pending_.load());
            notifyIdle();
        });
    }
}

int ReportUnit::start() {
    std::lock_guard<std::mutex> life(lifeMtx_);
    if (stopped_ || !input_) return 0;
    if (started_) return 1;
    if (TypedUnitBase<ReportRequest>::start() <= 0) return 0;
    started_ = true;
    return 1;
}

void ReportUnit::stop() {
    std::lock_guard<std::mutex> life(lifeMtx_);
    if (stopped_) return;
    stopped_ = true;
    TypedUnitBase<ReportRequest>::stop();   // 等当前请求处理完(含发布/入上传队列)
    drainInputQueue();                      // 取消未处理请求并立即归还其 FrameLease
    started_ = false;
    notifyIdle();
}

bool ReportUnit::submit(ReportRequest&& req) {
    if (!input_) {
        req.frame.reset();
        requestsDropped_.fetch_add(1);
        return false;
    }
    std::lock_guard<std::mutex> life(lifeMtx_);
    if (stopped_) {
        req.frame.reset();
        requestsDropped_.fetch_add(1);
        logx::warn("", "[report] stopped -> request rejected, frame released");
        notifyIdle();
        return false;
    }
    if (!started_) {
        if (TypedUnitBase<ReportRequest>::start() <= 0) {
            req.frame.reset();
            requestsDropped_.fetch_add(1);
            notifyIdle();
            return false;
        }
        started_ = true;
    }

    pending_.fetch_add(1);
    const int rc = TypedUnitBase<ReportRequest>::post(std::move(req));
    if (rc != 0) {
        auto prev = pending_.fetch_sub(1);
        (void)prev;
        req.frame.reset();                  // 入队失败: 所有权仍在 req, 立即归还帧
        requestsDropped_.fetch_add(1);
        logx::warn("", "[report] input queue rejected request (pending=%zu)", pending_.load());
        notifyIdle();
        return false;
    }
    requestsQueued_.fetch_add(1);
    notifyIdle();
    return true;
}

void ReportUnit::handleNow(ReportRequest& req) {
    try {
        process(req);
    } catch (const std::exception& e) {
        req.frame.reset();
        encodeFailed_.fetch_add(1);
        logx::warn("", "[report] process exception: %s", e.what());
    } catch (...) {
        req.frame.reset();
        encodeFailed_.fetch_add(1);
        logx::warn("", "[report] process unknown exception");
    }
    finishOnePending();
}

void ReportUnit::finishOnePending() {
    auto prev = pending_.fetch_sub(1);
    if (prev == 0) {
        logx::warn("", "[report] pending counter underflow");
        pending_.store(0);
    }
    requestsProcessed_.fetch_add(1);
    notifyIdle();
}

UnitMetrics ReportUnit::metrics() const {
    UnitMetrics m = TypedUnitBase<ReportRequest>::metrics();
    stages_.fill(m.stages);
    return m;
}

void ReportUnit::drainInputQueue() {
    if (!input_) return;
    std::size_t n = 0;
    ReportRequest req;
    while (input_->waitPop(req, 0)) {
        req.frame.reset();
        auto prev = pending_.fetch_sub(1);
        (void)prev;
        requestsDropped_.fetch_add(1);
        ++n;
    }
    if (n) logx::warn("", "[report] stop: cancelled %zu queued request(s), frames released", n);
}

void ReportUnit::notifyIdle() {
    {
        std::lock_guard<std::mutex> lk(idleMtx_);
    }
    idleCv_.notify_all();
}

bool ReportUnit::waitIdle(int timeoutMs) {
    std::unique_lock<std::mutex> lk(idleMtx_);
    if (timeoutMs < 0) timeoutMs = 0;
    return idleCv_.wait_for(lk, std::chrono::milliseconds(timeoutMs), [this] {
        return pending_.load() == 0;
    });
}

void ReportUnit::process(ReportRequest& req) {
    const ReportMeta& meta = req.meta;

    // —— 1) 收集需要编码的图：命中点各自一个 box；无框平台点/截图点共用 plain ——
    bool needPlain = false;
    std::vector<ReportImageBox> boxes;
    std::vector<int> pointBoxIndex(req.points.size(), -1);
    bool wantOriginal = false;
    bool wantSilent = false;
    for (std::size_t i = 0; i < req.points.size(); ++i) {
        const ReportPointVerdict& pt = req.points[i];
        if (pt.toPlatform) {
            if (pt.verdict.hasBox) {
                ReportImageBox box;
                box.x1 = pt.verdict.bx1; box.y1 = pt.verdict.by1;
                box.x2 = pt.verdict.bx2; box.y2 = pt.verdict.by2;
                box.text = pt.verdict.alarmDesc;
                pointBoxIndex[i] = static_cast<int>(boxes.size());
                boxes.push_back(std::move(box));
            } else {
                needPlain = true;
            }
        }
        if (pt.toOurs && !pt.silentText.empty() && !meta.silentUploadUrl.empty()) wantSilent = true;
    }
    wantOriginal = req.uploadOriginal && !meta.imageUploadUrl.empty();

    std::string plainB64;
    std::vector<std::string> boxedB64;
    const bool needImageEncode = needPlain || !boxes.empty();
    if (needImageEncode) {
        if (imageEncoder_ && req.frame && req.frame.pool()) {
            // 一帧只 decode 一次；plain 与各 box clone 由 encoder 内部完成。
            bool ok = false;
            {
                StageTimer t(stages_, kStageEncode);
                ok = imageEncoder_->encodeBatch(req.frame.handle(), *req.frame.pool(),
                                                needPlain, boxes, plainB64, boxedB64);
            }
            if (!ok) {
                encodeFailed_.fetch_add(1);
                logx::warn("", "[report] encodeBatch failed (preset=%d points=%zu) -> placeholder fallback",
                           meta.presetSn, req.points.size());
            }
        }
    }

    // —— 2) 需要图片上传时，原始 JPEG 只拷贝一次（多点上传统一共享） ——
    std::shared_ptr<const std::vector<std::uint8_t>> rawJpeg;
    std::string captureTime;
    const bool anyRawUpload = wantOriginal || wantSilent;
    if (anyRawUpload && uploadWorker_) {
        bool copied = false;
        {
            StageTimer t(stages_, kStageCopyJpeg);
            copied = copyFrameJpeg(req.frame, rawJpeg, captureTime);
        }
        if (!copied) {
            logx::warn("", "[report] copy frame JPEG failed (preset=%d) -> upload skipped", meta.presetSn);
        }
    }

    // 配图与 JPEG 拷贝都完成后立即归还帧槽；之后报告发布/上传排队不再持有帧。
    req.frame.reset();

    auto fillUploadCommon = [&](ImageUploadRequest& up) {
        up.ownedJpeg = rawJpeg;
        up.jpeg = rawJpeg ? rawJpeg->data() : nullptr;
        up.len = rawJpeg ? rawJpeg->size() : 0;
        up.channel = std::to_string(meta.localChannel);
        up.presetSn = meta.presetSn;
        up.captureTime = captureTime;
    };
    auto submitUpload = [&](ImageUploadRequest&& up, const char* what, int presetSn) -> bool {
        if (!uploadWorker_) {
            uploadRequestsRejected_.fetch_add(1);
            logx::warn("", "[%s] upload not queued: no UploadWorker (preset=%d)", what, presetSn);
            return false;
        }
        if (!up.ownedJpeg || up.len == 0) {
            uploadRequestsRejected_.fetch_add(1);
            logx::warn("", "[%s] upload not queued: empty JPEG (preset=%d)", what, presetSn);
            return false;
        }
        const std::size_t bytes = up.len;
        bool accepted = false;
        {
            StageTimer t(stages_, kStageUpload);
            accepted = uploadWorker_->submit(std::move(up));
        }
        if (!accepted) {
            uploadRequestsRejected_.fetch_add(1);
            logx::warn("", "[%s] upload not queued (preset=%d, %zu bytes)", what, presetSn, bytes);
            return false;
        }
        uploadRequestsQueued_.fetch_add(1);
        return true;
    };

    // —— 3) 抓图/采集线：一帧原图只发一次 inspection/upload ——
    if (wantOriginal) {
        ImageUploadRequest up;
        fillUploadCommon(up);
        up.url = meta.imageUploadUrl;
        up.kind = ImageUploadKind::INSPECTION;
        const std::size_t bytes = up.len;
        if (submitUpload(std::move(up), "snapshot", meta.presetSn)) {
            logx::info("", "[preset %d] snapshot upload queued (ch=%d, %zu bytes)",
                       meta.presetSn, meta.localChannel, bytes);
        }
    }

    // —— 4) 逐业务点出平台报告 / 静默上传（值快照，不读任何路线/标定/阈值状态） ——
    for (std::size_t i = 0; i < req.points.size(); ++i) {
        const ReportPointVerdict& pt = req.points[i];
        if (pt.toPlatform) {
            std::size_t imgSize = 0;
            {
                StageTimer t(stages_, kStageReport);
                std::string imgB64 = plainB64;
                if (pt.verdict.hasBox) {
                    const int bi = pointBoxIndex[i];
                    if (bi >= 0 && static_cast<std::size_t>(bi) < boxedB64.size() && !boxedB64[bi].empty())
                        imgB64 = boxedB64[bi];
                }
                const auto nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                JsonPtr rep = assembleYyReport(meta.taskName, meta.sipId, meta.channel,
                                               pt.name, meta.presetSn, pt.busId, pt.calType,
                                               pt.platformSeq, meta.totalPoints, pt.verdict,
                                               nowMs, imgB64);
                Message ev;
                ev.type = MsgType::EVENT;
                ev.origin = ProtocolId::MQTT;
                ev.payload.topic = topics::kEvtInspectionReport;
                ev.payload.json = rep;
                ev.egressUrl   = meta.alarmUpload;
                ev.egressToken = meta.token;
                if (bus_) bus_->publish(ev);
                imgSize = imgB64.size();
            }
            reportsGenerated_.fetch_add(1);
            logx::info("", "[preset %d/bus %d] reported (%d/%d) img=%zuB",
                       meta.presetSn, pt.busId, pt.platformSeq, meta.totalPoints, imgSize);
        }

        if (pt.toOurs && !pt.silentText.empty()) {
            if (meta.silentUploadUrl.empty()) continue;   // 未配置静默服务: 与旧语义一致, 静默跳过
            ImageUploadRequest up;
            fillUploadCommon(up);
            up.url        = meta.silentUploadUrl;
            up.kind       = ImageUploadKind::SILENT;
            up.resultText = pt.silentText;
            up.confidence = static_cast<double>(pt.verdict.confidence);
            submitUpload(std::move(up), "silent", meta.presetSn);
        }
    }
}

} // namespace iotbox