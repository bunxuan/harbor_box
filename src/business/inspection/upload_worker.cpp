// upload_worker.cpp — 图片上传后台服务：有界条数+字节队列、单线程网络上传、生命周期收口
#include "iotbox/business/report_unit.h"

#include "iotbox/core/logx.h"

#include <chrono>
#include <cstdio>
#include <string>

namespace iotbox {

UploadWorker::UploadWorker() = default;
UploadWorker::~UploadWorker() { stop(); }

void UploadWorker::setLimits(std::size_t maxCount, std::size_t maxBytes) {
    std::lock_guard<std::mutex> lk(mtx_);
    maxCount_ = maxCount ? maxCount : 1;
    maxBytes_ = maxBytes ? maxBytes : 1;
}

bool UploadWorker::start() {
    std::lock_guard<std::mutex> life(lifeMtx_);
    return startLocked();
}

bool UploadWorker::startLocked() {
    if (stopped_) return false;
    if (started_) return true;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        running_ = true;
    }
    try {
        th_ = std::thread(&UploadWorker::loop, this);
    } catch (...) {
        std::lock_guard<std::mutex> lk(mtx_);
        running_ = false;
        return false;
    }
    started_ = true;
    return true;
}

void UploadWorker::stop() {
    std::lock_guard<std::mutex> life(lifeMtx_);
    if (stopped_) return;
    stopped_ = true;

    std::deque<ImageUploadRequest> leftovers;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        running_ = false;
        leftovers.swap(q_);
        bytes_ = 0;
    }
    if (!leftovers.empty()) {
        dropped_.fetch_add(leftovers.size());
        queued_.fetch_sub(leftovers.size());
        logx::warn("", "[upload] stop: cancelled %zu queued upload(s)", leftovers.size());
    }
    cv_.notify_all();

    if (th_.joinable()) {
        if (th_.get_id() == std::this_thread::get_id()) th_.detach();
        else th_.join();
    }
    started_ = false;
    // leftovers 离开作用域释放其 ownedJpeg。
}

bool UploadWorker::submit(ImageUploadRequest&& req) {
    if (!uploader_ || req.url.empty() || !req.ownedJpeg || req.len == 0 || !req.jpeg) return false;

    std::lock_guard<std::mutex> life(lifeMtx_);
    if (stopped_) return false;
    if (!startLocked()) return false;

    const std::size_t len = req.len;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (len > maxBytes_ || q_.size() >= maxCount_ || bytes_ + len > maxBytes_) {
            dropped_.fetch_add(1);
            logx::warn("", "[upload] queue rejected: %s (len=%zu, queued=%zu, bytes=%zu/%zu)",
                       req.url.c_str(), len, q_.size(), bytes_, maxBytes_);
            return false;
        }
        q_.push_back(std::move(req));
        bytes_ += len;
        queued_.fetch_add(1);
    }
    cv_.notify_one();
    return true;
}

void UploadWorker::loop() {
    for (;;) {
        ImageUploadRequest req;
        {
            std::unique_lock<std::mutex> lk(mtx_);
            cv_.wait_for(lk, std::chrono::milliseconds(50), [this] {
                return !running_ || !q_.empty();
            });
            if (!running_) break;
            if (q_.empty()) continue;
            req = std::move(q_.front());
            q_.pop_front();
            bytes_ -= req.len;
            queued_.fetch_sub(1);
            active_ = true;
        }

        const int status = uploader_ ? uploader_->upload(req) : 0;
        if (status >= 200 && status < 300) {
            ok_.fetch_add(1);
            logx::info("", "[%s] upload OK (ch=%s preset=%d len=%zu status=%d)",
                       req.kind == ImageUploadKind::SILENT ? "silent" : "snapshot",
                       req.channel.c_str(), req.presetSn, req.len, status);
        } else {
            failed_.fetch_add(1);
            logx::warn("", "[%s] upload FAILED (ch=%s preset=%d len=%zu status=%d)",
                       req.kind == ImageUploadKind::SILENT ? "silent" : "snapshot",
                       req.channel.c_str(), req.presetSn, req.len, status);
        }

        {
            std::lock_guard<std::mutex> lk(mtx_);
            active_ = false;
        }
        cv_.notify_all();
    }
    {
        std::lock_guard<std::mutex> lk(mtx_);
        active_ = false;
    }
    cv_.notify_all();
}

std::size_t UploadWorker::queuedBytes() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return bytes_;
}

bool UploadWorker::waitIdle(int timeoutMs) {
    std::unique_lock<std::mutex> lk(mtx_);
    if (timeoutMs < 0) timeoutMs = 0;
    return cv_.wait_for(lk, std::chrono::milliseconds(timeoutMs), [this] {
        return q_.empty() && !active_;
    });
}

} // namespace iotbox