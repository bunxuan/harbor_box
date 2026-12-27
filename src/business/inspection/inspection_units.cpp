// inspection_units.cpp — L2 下层：巡检的两个执行单元与预置位抓拍时序
//
// PresetCapturer  : gotoPreset -> 驻留 -> snapshot -> 清晰度重试 -> ECC 偏移 -> 帧回池
// YyCaptureUnit   : 消费 RunRequest，按 presets 顺序逐物理位执行，回流 CapturedEvent
// YyInferUnit     : 消费 InferRequest，IInspector 的唯一调用者，回流 RecognizedEvent
// 两个单元都只认强类型消息(inspection_flow.h)，不读编排者的内部状态；帧的移交/归还在队列边界上一进一出。
#include "iotbox/business/business.h"

#include "iotbox/core/logx.h"
#include "iotbox/core/topics.h"
#include "iotbox/vision/offset_estimator.h"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

namespace iotbox {

// ==================================================================
//  预置位抓拍时序: goto 经控制服务, snapshot 走设备能力
// ==================================================================
void PresetCapturer::attach(IPresetCamera* cam, IDeviceControlService* ctl, DeviceId cameraId,
                            FrameBlockPool* pool, const HikConfig& cfg,
                            IOffsetEstimator* offset,
                            IClarityEstimator* clarity) {
    cam_ = cam; ctl_ = ctl; cameraId_ = cameraId; pool_ = pool; cfg_ = cfg;
    offset_ = offset;
    clarity_ = clarity;
}

CaptureOutcome PresetCapturer::capturePreset(int channel, int presetSn,
                                             const std::string& standardImagePath,
                                             const std::function<bool()>& cancelled) {
    // 结果行(耗时/清晰度/尝试次数/偏移)在采图内部收口: 每次重拍的代价只有这里清楚;
    //   调用方 doRun 只保留"路线级"进度行, 主干不再为日志留临时变量。
    CaptureOutcome oc;
    const auto t0 = std::chrono::steady_clock::now();
    auto isCancelled = [&]() { return cancelled && cancelled(); };
    auto logResult = [&](bool ok) {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - t0).count();
        if (ok) {
            logx::info("capture", "preset %d: ok clarity=%.0f attempts=%d dx=%.2f dy=%.2f (%lldms)",
                       presetSn, static_cast<double>(oc.meta.clarity),
                       static_cast<int>(oc.meta.attempts),
                       static_cast<double>(oc.meta.dx), static_cast<double>(oc.meta.dy),
                       static_cast<long long>(ms));
        } else {
            logx::warn("capture", "preset %d: FAILED (no frame) after %d attempt(s) (%lldms)",
                       presetSn, static_cast<int>(oc.meta.attempts), static_cast<long long>(ms));
        }
    };
    if (isCancelled()) return oc;
    if (!cam_ || !ctl_) { logResult(false); return oc; }
    Json a = Json::object();
    a["action"] = Json("gotoPreset");
    a["channel"] = Json(static_cast<std::int64_t>(channel));
    a["presetSn"] = Json(static_cast<std::int64_t>(presetSn));
    if (ctl_->control(cameraId_, "gotoPreset", makeJson(std::move(a))) != 0) {
        logResult(false);
        return oc;
    }
    // 驻留切成 50ms 片检查取消：停止/换任务不必等完整 dwellMs 才退出。
    const auto dwellEnd = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(cfg_.dwellMs > 0 ? cfg_.dwellMs : 0);
    while (std::chrono::steady_clock::now() < dwellEnd) {
        if (isCancelled()) return oc;
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                              dwellEnd - std::chrono::steady_clock::now()).count();
        std::this_thread::sleep_for(std::chrono::milliseconds(std::min<std::int64_t>(50, std::max<std::int64_t>(0, left))));
    }
    if (isCancelled()) return oc;

    for (int attempt = 1; attempt <= cfg_.maxRetries; ++attempt) {
        if (isCancelled()) return oc;
        oc.meta.attempts = attempt;
        FrameHandle fh;
        if (!cam_->snapshot(channel, cfg_.captureWidth, cfg_.captureHeight, oc.meta, fh)) {
            continue;
        }
        if (isCancelled()) {
            if (fh && pool_) pool_->release(fh);
            return oc;
        }
        // 清晰度: 真机设备侧拿不到, 由 vision 层按 Python get_img_clarity 口径补算
        //   (灰度 -> 四边各去 20% -> Laplacian(CV_64F).var())，门限仍是 cfg.clarityThreshold。
        if (clarity_ && pool_ && cfg_.clarityThreshold > 0.f) {
            float score = oc.meta.clarity;
            if (clarity_->estimate(fh, *pool_, score)) oc.meta.clarity = score;
        }
        // 同 Python: 第 maxRetries 次仍糊也照用（不丢点），只在中间轮次重拍。
        if (oc.meta.clarity >= cfg_.clarityThreshold || attempt == cfg_.maxRetries) {
            if (isCancelled()) {
                if (fh && pool_) pool_->release(fh);
                return oc;
            }
            // 标准图 ECC 偏移：抓到清晰帧后算一次，写回 meta 供 judge 扣减。
            if (offset_ && !standardImagePath.empty()) {
                float dx = 0.f, dy = 0.f;
                if (offset_->estimate(fh, *pool_, standardImagePath, dx, dy)) {
                    oc.meta.dx = dx;
                    oc.meta.dy = dy;
                } else {
                    oc.meta.dx = 0.f;      // 偏移失败不阻断采图，退化为零偏移
                    oc.meta.dy = 0.f;
                }
            }
            if (isCancelled()) {
                if (fh && pool_) pool_->release(fh);
                return oc;
            }
            oc.frame = fh;
            oc.ok = true;
            ++captured_;
            if (oc.meta.clarity < cfg_.clarityThreshold)
                logx::warn("capture", "preset %d last attempt clarity %.0f < %.0f, use anyway (same as python)",
                           presetSn, static_cast<double>(oc.meta.clarity),
                           static_cast<double>(cfg_.clarityThreshold));
            logResult(true);
            return oc;
        }
        if (pool_) pool_->release(fh);                            // 模糊帧归池, 再拍
    }
    logResult(false);
    return oc;
}

bool PresetCapturer::goHome(int channel) {
    if (!ctl_) return false;
    Json a = Json::object();
    a["action"] = Json("gotoPreset");
    a["channel"] = Json(static_cast<std::int64_t>(channel));
    a["presetSn"] = Json(1);
    return ctl_->control(cameraId_, "gotoPreset", makeJson(std::move(a))) == 0;
}

// ==================================================================
//  永耀采图单元: "动+看"的执行者(goto -> 驻留 -> 抓图 -> 清晰度重试 -> 帧入池)
// ==================================================================
void YyCaptureUnit::init(RuntimeManager& rt) {
    TypedUnitBase<RunRequest>::init(rt);
    if (input_) {
        input_->setDiscardHook([this](RunRequest& r) {
            if (orch_) orch_->onRouteDropped(r.routeId);
        });
    }
}

void YyCaptureUnit::attach(DeviceManager* devices, IDeviceControlService* ctl, DeviceId cameraId,
                           FrameBlockPool* pool, const HikConfig& cfg,
                           InspectionOrchestrator* orch,
                           IOffsetEstimator* offset,
                           IClarityEstimator* clarity) {
    orch_ = orch;
    pool_ = pool;
    IPresetCamera* cam = nullptr;
    if (devices) cam = dynamic_cast<IPresetCamera*>(devices->find(cameraId));
    if (!cam) logx::warn("capture", "device %llu has no preset camera capability",
                         static_cast<unsigned long long>(cameraId));
    capturer_.attach(cam, ctl, cameraId, pool, cfg, offset, clarity);
}

void YyCaptureUnit::handleNow(RunRequest& req) {
    // epoch 是单调任务代数：旧路线(含停止前排队项)直接作废；不再有独立的 abort 标志可被新路线清零。
    if (req.epoch != epoch_.load()) return;
    if (!running_.load()) return;
    doRun(req);
}

void YyCaptureUnit::stop() {
    TypedUnitBase<RunRequest>::stop();
    if (!input_) return;
    RunRequest r;
    while (input_->waitPop(r, 0)) {
        if (orch_) orch_->onRouteDropped(r.routeId);
    }
}

// "bus 2..13" / "bus 17..28 + 122..127": 组内 busId 常不连续(preset4 = 17..28 + 122..127),
//   逐段压缩比 "bus 17..127" 更不容易被读成 111 个点; 空组给 "bus -"。
static std::string pointsSpan(const std::vector<InspectionPoint>& points) {
    const std::size_t n = points.size();
    if (n == 0) return "bus -";
    std::string out = "bus ";
    std::size_t segStart = 0;
    bool firstSeg = true;
    for (std::size_t i = 1; i <= n; ++i) {
        bool segEnd = (i == n);
        if (!segEnd) {
            const int cur  = points[i].busId;
            const int prev = points[i - 1].busId;
            segEnd = (cur != prev + 1);
        }
        if (!segEnd) continue;
        const int lo = points[segStart].busId;
        const int hi = points[i - 1].busId;
        char buf[48];
        if (lo == hi) std::snprintf(buf, sizeof(buf), "%d", lo);
        else std::snprintf(buf, sizeof(buf), "%d..%d", lo, hi);
        if (!firstSeg) out += " + ";
        out += buf;
        firstSeg = false;
        segStart = i;
    }
    return out;
}

// 一帧的移交只有一次机会: 句柄随 CapturedEvent 转交编排者, 队列满/拒绝则当场归池。
//   不带 points: 点表留在编排者自己的 ChannelRoute 里, 这条事件只描述"哪个位、拍成没、偏多少"。
static void emitCaptured(InspectionOrchestrator* orch, FrameBlockPool* pool,
                         const std::string& routeId, int ch, int sn,
                         const CaptureOutcome& out) {
    CapturedEvent ev;
    ev.routeId  = routeId;
    ev.channel  = ch;
    ev.presetSn = sn;
    ev.ok       = out.ok;
    ev.attempts = out.meta.attempts;
    ev.clarity  = out.meta.clarity;
    ev.dx       = out.meta.dx;
    ev.dy       = out.meta.dy;
    if (out.ok) ev.frame = out.frame;
    const int posted = orch ? orch->post(OrchMessage(std::move(ev))) : -1;
    if (posted != 0) {
        if (out.ok && pool) pool->release(out.frame);   // 队列满/无编排者: 归还句柄
        if (orch) orch->onCapturedDropped(routeId, sn); // 明确收口，避免路线永远等不到该点
    }
}

void YyCaptureUnit::doRun(const RunRequest& req) {
    const std::string& routeId = req.routeId;
    const int ch = (req.channel > 0) ? req.channel : 1;
    const std::vector<InspectionPreset>& presets = req.presets;
    const std::uint32_t reqEpoch = req.epoch;
    auto cancelled = [this, reqEpoch]() {
        return !running_.load() || epoch_.load() != reqEpoch;
    };

    // 整条路线在本线程顺序执行; 每个物理预置位之间、驻留切片与抓图重试边界检查 epoch/running。
    // presets 已由编排者按 presetSn 归并: 一个 preset = 一次 goto/抓图/ECC/推理,
    //   其下 points 是该物理位要判定的业务点(1~18 个)。一帧只服务一次推理, 无需按点数 retain。
    std::size_t i = 0, served = 0;
    for (; i < presets.size(); ++i) {
        if (cancelled()) break;
        const InspectionPreset& g = presets[i];
        const int sn = g.presetSn;
        const std::size_t nPts = g.points.size();

        // 进度行: 采图是整条流程最慢的一段(秒级), 没有这行就只能等 route 收口才知道卡在哪
        logx::info("capture", "(%zu/%zu) preset %d: %zu point(s) %s, goto/snapshot...",
                   i + 1, presets.size(), sn, nPts, pointsSpan(g.points).c_str());
        served += nPts;

        const auto out = capturer_.capturePreset(ch, sn, g.standardImg, cancelled);
        if (cancelled()) {
            if (out.ok && pool_) pool_->release(out.frame);   // 取消时归还已抓到的帧
            break;
        }
        if (out.ok) ++captured_;
        emitCaptured(orch_, pool_, routeId, ch, sn, out);
    }
    logx::info("capture", "route %s: %zu preset(s) -> service %zu point(s)",
               routeId.c_str(), i, served);

    // 正常跑完回 1 号预置位；被取消时不再拖一次控制指令，尽快退出让 stop() join 完成。
    if (!cancelled()) capturer_.goHome(ch);
}

// ==================================================================
//  永耀推理单元: IInspector 的唯一调用者(仿真 Mock / 真机 RKNN)
// ==================================================================
void YyInferUnit::init(RuntimeManager& rt) {
    TypedUnitBase<InferRequest>::init(rt);
    if (input_) {
        input_->setDiscardHook([this](InferRequest& r) {
            const std::string routeId = r.routeId;
            const int sn = r.presetSn;
            if (r.frame && pool_) pool_->release(r.frame);
            if (orch_) orch_->onRecognizedDropped(routeId, sn);
        });
    }
}

void YyInferUnit::stop() {
    TypedUnitBase<InferRequest>::stop();
    if (!input_) return;
    InferRequest r;
    while (input_->waitPop(r, 0)) {
        if (r.frame && pool_) pool_->release(r.frame);
        if (orch_) orch_->onRecognizedDropped(r.routeId, r.presetSn);
    }
}

void YyInferUnit::attach(FrameBlockPool* pool, IInspector* insp, InspectionOrchestrator* orch) {
    pool_      = pool;
    inspector_ = insp;
    orch_      = orch;
}

void YyInferUnit::handleNow(InferRequest& req) {
    const FrameHandle fh = req.frame;

    InferenceResult result;
    if (inspector_ && pool_ && fh) {
        result = inspector_->recognize(req.channel, req.presetSn, fh, *pool_);
    } else {
        result.status = InferenceStatus::ModelUnavailable;   // 无 inspector/帧: 明确失败，不伪装未检出
    }
    // 帧不在这里归还: 报告要画框出图, 句柄随 RecognizedEvent 转交编排者, 由它统一 release。

    // 识别框保持原始(抓图域)坐标: 偏移只在 judge 里扣一次, 避免双重平移
    RecognizedEvent ev;
    ev.routeId  = req.routeId;
    ev.channel  = req.channel;
    ev.presetSn = req.presetSn;
    ev.dx       = req.dx;
    ev.dy       = req.dy;
    ev.frame    = fh;
    ev.status   = result.status;
    ev.failedTypeMask = result.failedTypeMask;
    ev.recs     = std::move(result.recs);
    // 不带 points: 编排者按 presetSn 从自己的路线里取点表, 这里只回"识别出了什么"。
    if (orch_) {
        const int posted = orch_->post(OrchMessage(std::move(ev)));
        if (posted != 0) {
            if (fh && pool_) pool_->release(fh);   // 编排者队列满/拒绝: 自己归还
            orch_->onRecognizedDropped(req.routeId, req.presetSn);   // 明确收口
        }
    } else if (fh && pool_) {
        pool_->release(fh);
    }
}

} // namespace iotbox
