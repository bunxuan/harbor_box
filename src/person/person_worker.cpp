#include "iotbox/person/person_worker.h"

#include "iotbox/core/json.h"
#include "iotbox/core/logx.h"
#include "iotbox/driver/driver.h"
#include "iotbox/presentation/presentation.h"
#include "iotbox/vision/frame_image.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>

namespace iotbox {

namespace {

struct PostJob {
    std::string body;
    std::string alarm;
    int         channel = 0;
};

std::string nowString() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
    return buf;
}

// 一个告警的配图：整帧 + 指定框(绿色 2px，与 Python draw_utility 同款) -> JPEG q85 -> base64
std::string encodeFrame(const cv::Mat& bgr, const std::vector<PersonDetection>& boxes) {
    cv::Mat out = bgr.clone();
    for (const PersonDetection& d : boxes) {
        cv::rectangle(out, cv::Point(static_cast<int>(d.x1), static_cast<int>(d.y1)),
                      cv::Point(static_cast<int>(d.x2), static_cast<int>(d.y2)),
                      cv::Scalar(0, 255, 0), 2);
    }
    std::vector<unsigned char> jpeg;
    const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 85};
    if (!cv::imencode(".jpg", out, jpeg, params)) return std::string();
    return base64Encode(jpeg);
}

} // namespace

struct PersonWorker::Impl {
    PersonWorkerConfig cfg;
    IHttpClient*       http = nullptr;

    std::unique_ptr<CurlCliNvrHttpClient> nvrHttp;
    std::unique_ptr<NvrDevice>            dev;
    PersonInspector                       inspector;

    std::thread workerTh;
    std::thread egressTh;
    std::atomic<bool> running{false};
    std::atomic<bool> stop{false};

    std::mutex              sleepMtx;
    std::condition_variable sleepCv;

    std::mutex              qMtx;
    std::condition_variable qCv;
    std::deque<PostJob>     q;
    static constexpr std::size_t kMaxQueue = 32;

    std::atomic<unsigned long> cycles{0};
    std::atomic<unsigned long> captures{0};
    std::atomic<unsigned long> captureFail{0};
    std::atomic<unsigned long> alarms{0};
    std::atomic<unsigned long> posts{0};
    std::atomic<unsigned long> postFail{0};

    void cycle();
    void workerLoop();
    void egressLoop();
    void postJob(const PostJob& job);
    void drainEgress();
    void enqueue(PostJob&& job);
};

void PersonWorker::Impl::enqueue(PostJob&& job) {
    {
        std::lock_guard<std::mutex> g(qMtx);
        if (q.size() >= kMaxQueue) {
            q.pop_front();               // 背压：丢最旧，别让上报拖住采集
            ++postFail;
        }
        q.push_back(std::move(job));
    }
    qCv.notify_one();
}

void PersonWorker::Impl::cycle() {
    // 联调口子：IOTBOX_PERSON_DEBUG_FRAME=<图片路径> 时直接用该图代替 NVR 抓图，
    // 用来在没有相机/没有人的现场验证「推理 -> 告警 -> 上报」这一段（生产不设置即不生效）。
    const char* debugFrame = std::getenv("IOTBOX_PERSON_DEBUG_FRAME");

    for (const PersonChannelCfg& ch : cfg.channels) {
        if (stop.load()) return;

        FrameHandle fh{};
        YyCaptureMeta meta{};
        FrameMeta fm{};
        cv::Mat bgr;

        if (debugFrame && *debugFrame) {
            bgr = cv::imread(debugFrame, cv::IMREAD_COLOR);
            if (bgr.empty()) {
                ++captureFail;
                logx::warn("person", "debug frame decode failed: %s", debugFrame);
                continue;
            }
            ++captures;
        } else {
            if (!dev->snapshot(ch.channel, cfg.captureWidth, cfg.captureHeight, meta, fh)) {
                ++captureFail;
                logx::warn("person", "ch=%d snapshot failed", ch.channel);
                continue;
            }
            ++captures;

            const void* data = dev->pool().map(fh);
            if (dev->pool().getMeta(fh, fm) && fm.bytesUsed > 0 && data) {
                cv::Mat raw(1, static_cast<int>(fm.bytesUsed), CV_8UC1, const_cast<void*>(data));
                if (fm.format == FrameFormat::JPEG) {
                    bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
                } else if (fm.format == FrameFormat::BGR && fm.width > 0 && fm.height > 0) {
                    bgr = cv::Mat(fm.height, fm.width, CV_8UC3, const_cast<void*>(data)).clone();
                }
            }
            dev->pool().release(fh);
        }


        if (bgr.empty()) {
            logx::warn("person", "ch=%d decode failed (%u bytes)",
                       ch.channel, static_cast<unsigned>(fm.bytesUsed));
            continue;
        }
        if (bgr.cols != cfg.captureWidth || bgr.rows != cfg.captureHeight) {
            cv::Mat resized;
            cv::resize(bgr, resized, cv::Size(cfg.captureWidth, cfg.captureHeight));
            bgr = resized;
        }

        const auto t0 = std::chrono::steady_clock::now();
        std::vector<PersonDetection> dets;
        if (!inspector.recognize(bgr, dets)) {
            logx::warn("person", "ch=%d inference failed", ch.channel);
            continue;
        }
        const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - t0).count();

        // Python yongyao_silence.do_silence 的三条规则：全框 -> 闯入；head -> 未戴帽；fall -> 跌倒
        struct Alarm { const char* msg; std::vector<PersonDetection> boxes; };
        std::vector<Alarm> list;
        if (!dets.empty()) list.push_back({"人员闯入", dets});
        std::vector<PersonDetection> heads, falls;
        for (const PersonDetection& d : dets) {
            if (d.cls == "head") heads.push_back(d);
            else if (d.cls == "fall") falls.push_back(d);
        }
        if (!heads.empty()) list.push_back({"检测到未佩戴安全帽", heads});
        if (!falls.empty()) list.push_back({"检测到人员跌倒", falls});

        for (const Alarm& a : list) {
            const std::string imageB64 = encodeFrame(bgr, a.boxes);
            if (imageB64.empty()) {
                logx::warn("person", "ch=%d encode image failed, skip alarm '%s'",
                           ch.channel, a.msg);
                continue;
            }
            Json req = Json::object();
            req["alarmInfo"]      = Json(a.msg);
            req["channel_number"] = Json(ch.businessChannel);
            req["device_num"]     = Json(cfg.sip);
            req["image"]          = Json(imageB64);
            req["status"]         = Json(1);
            req["time"]           = Json(nowString());
            enqueue(PostJob{req.dump(), a.msg, ch.channel});
            ++alarms;
        }

        logx::info("person", "ch=%d dets=%zu head=%zu fall=%zu alarms=%zu (%lldms)",
                   ch.channel, dets.size(), heads.size(), falls.size(), list.size(), ms);
    }
    ++cycles;
}

void PersonWorker::Impl::workerLoop() {
    using clock = std::chrono::steady_clock;
    auto next = clock::now();
    while (!stop.load()) {
        cycle();
        next += std::chrono::milliseconds(cfg.intervalMs);
        std::unique_lock<std::mutex> lk(sleepMtx);
        sleepCv.wait_until(lk, next, [this] { return stop.load(); });
        const auto now = clock::now();
        if (next < now) next = now;      // 这轮超时了就别补跑，直接从当下重新计时
    }
}

void PersonWorker::Impl::postJob(const PostJob& job) {
    if (!http || cfg.reportUrl.empty()) {
        logx::warn("person", "no http client / report_url, drop alarm '%s' (ch=%d)",
                   job.alarm.c_str(), job.channel);
        ++postFail;
        return;
    }
    const int code = http->post(cfg.reportUrl, cfg.token, job.body);
    if (code >= 200 && code < 300) {
        ++posts;
        logx::info("person", "POST %s ch=%d ok (%d)", job.alarm.c_str(), job.channel, code);
    } else {
        ++postFail;
        logx::warn("person", "POST %s ch=%d failed (code=%d)",
                   job.alarm.c_str(), job.channel, code);
    }
}

void PersonWorker::Impl::egressLoop() {
    for (;;) {
        PostJob job;
        {
            std::unique_lock<std::mutex> lk(qMtx);
            qCv.wait(lk, [this] { return stop.load() || !q.empty(); });
            if (q.empty()) {
                if (stop.load()) return;
                continue;
            }
            job = std::move(q.front());
            q.pop_front();
        }
        postJob(job);
    }
}

void PersonWorker::Impl::drainEgress() {
    for (;;) {
        PostJob job;
        {
            std::lock_guard<std::mutex> g(qMtx);
            if (q.empty()) return;
            job = std::move(q.front());
            q.pop_front();
        }
        postJob(job);
    }
}

PersonWorker::PersonWorker() : impl_(std::make_unique<Impl>()) {}

PersonWorker::~PersonWorker() {
    stop();
    if (impl_->dev) impl_->dev->close();
}

bool PersonWorker::init(const PersonWorkerConfig& cfg, IHttpClient* http, std::string& err) {
    impl_->cfg = cfg;
    impl_->http = http;

    if (cfg.channels.empty()) { err = "channels 为空"; return false; }

    if (!impl_->inspector.load(cfg.inspector, err)) return false;

    impl_->nvrHttp = std::make_unique<CurlCliNvrHttpClient>(cfg.nvrUser, cfg.nvrPass, 10);
    impl_->dev = std::make_unique<NvrDevice>(4, cfg.framePoolBytes);
    impl_->dev->setHttpClient(impl_->nvrHttp.get());
    impl_->dev->configureNvr(cfg.nvrIp, cfg.nvrUser, cfg.nvrPass, cfg.channels.front().channel,
                             cfg.captureWidth, cfg.captureHeight);

    DeviceConfig dc;
    dc.id = 7001;
    dc.name = "person-nvr";
    dc.type = DeviceType::NVR;
    if (impl_->dev->open(dc) != 0) {
        err = "nvr open failed: " + cfg.nvrIp;
        return false;
    }
    return true;
}

void PersonWorker::start() {
    if (impl_->running.load()) return;
    impl_->stop.store(false);
    impl_->running.store(true);
    impl_->workerTh = std::thread([this] { impl_->workerLoop(); });
    impl_->egressTh = std::thread([this] { impl_->egressLoop(); });
}

void PersonWorker::stop() {
    if (!impl_->running.exchange(false)) return;
    impl_->stop.store(true);
    impl_->sleepCv.notify_all();
    impl_->qCv.notify_all();
    if (impl_->workerTh.joinable()) impl_->workerTh.join();
    if (impl_->egressTh.joinable()) impl_->egressTh.join();
}

bool PersonWorker::running() const { return impl_->running.load(); }

void PersonWorker::runOnce() {
    impl_->stop.store(false);
    impl_->cycle();
    impl_->drainEgress();     // --once 没起 egress 线程，这里同步把队列发完
}

PersonWorker::Stats PersonWorker::stats() const {
    Stats s;
    s.cycles      = impl_->cycles.load();
    s.captures    = impl_->captures.load();
    s.captureFail = impl_->captureFail.load();
    s.alarms      = impl_->alarms.load();
    s.posts       = impl_->posts.load();
    s.postFail    = impl_->postFail.load();
    return s;
}

} // namespace iotbox


