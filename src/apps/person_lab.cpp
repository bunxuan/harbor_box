// person_lab.cpp — 人员业务真机单通道探针
//
// 一条最小链路：NVR 抓一帧(ISAPI picture) -> 双模型推理 -> 打印/落图，不上报、不常驻。
// 用途：在板端确认「采集 + RKNN」这段是通的，和离线 person_probe 分开排障。
//
// 用法: iotbox_person_lab <person_lab.json> [--channel N] [--frames N]
#include "iotbox/core/json.h"
#include "iotbox/driver/driver.h"
#include "iotbox/business/person/person_config.h"
#include "iotbox/business/person/person_inspector.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdlib>
#include <thread>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace iotbox;

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <person_lab.json> [--channel N] [--frames N]\n", argv[0]);
        return 2;
    }
    const std::string cfgPath = argv[1];
    int channelOverride = -1;
    int framesOverride = -1;
    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--channel" && i + 1 < argc) channelOverride = std::atoi(argv[++i]);
        else if (a == "--frames" && i + 1 < argc) framesOverride = std::atoi(argv[++i]);
        else { std::fprintf(stderr, "[lab] unknown arg: %s\n", a.c_str()); return 2; }
    }

    JsonPtr root;
    std::string err;
    if (!loadJsonFromFile(cfgPath, root, err)) {
        std::fprintf(stderr, "[lab] %s\n", err.c_str());
        return 1;
    }
    PersonInspectorConfig ic;
    if (!parsePersonInspectorConfig(*root, ic, err)) {
        std::fprintf(stderr, "[lab] %s\n", err.c_str());
        return 1;
    }

    const std::string ip   = root->at("nvr_ip").asString("");
    const std::string user = root->at("nvr_username").asString("admin");
    const std::string pass = root->at("nvr_password").asString("");
    const int channel      = channelOverride > 0 ? channelOverride
                                                 : static_cast<int>(root->at("channel").asInt(1));
    const int frames       = framesOverride > 0 ? framesOverride
                                                : static_cast<int>(root->at("frames").asInt(3));
    const int intervalMs   = static_cast<int>(root->at("interval_ms").asInt(800));
    const std::size_t poolBytes = static_cast<std::size_t>(
                                       root->at("frame_pool_bytes").asInt(512 * 1024));
    const std::string dumpDir = root->at("dump_dir").asString("");

    if (ip.empty() || pass.empty()) {
        std::fprintf(stderr, "[lab] nvr_ip / nvr_password 未配置\n");
        return 1;
    }

    PersonInspector inspector;
    if (!inspector.load(ic, err)) {
        std::fprintf(stderr, "[lab] model load failed: %s\n", err.c_str());
        return 4;
    }

    CurlCliNvrHttpClient nvrHttp(user, pass, 10);
    NvrDevice dev(4, poolBytes);
    dev.setHttpClient(&nvrHttp);
    dev.configureNvr(ip, user, pass, channel, ic.captureWidth, ic.captureHeight);

    DeviceConfig dc;
    dc.id = 7001;
    dc.name = "person-lab-nvr";
    dc.type = DeviceType::NVR;
    if (dev.open(dc) != 0) {
        std::fprintf(stderr, "[lab] nvr open failed: %s\n", ip.c_str());
        return 3;
    }
    if (dumpDir.empty()) {
        std::printf("[lab] nvr=%s channel=%d capture=%dx%d frames=%d\n",
                    ip.c_str(), channel, ic.captureWidth, ic.captureHeight, frames);
    } else {
        fs::create_directories(dumpDir);
        std::printf("[lab] nvr=%s channel=%d capture=%dx%d frames=%d dump=%s\n",
                    ip.c_str(), channel, ic.captureWidth, ic.captureHeight, frames,
                    dumpDir.c_str());
    }

    std::size_t okFrames = 0, totalDet = 0;
    int headCount = 0, helmetCount = 0, fallCount = 0;
    const auto tAll = std::chrono::steady_clock::now();

    for (int n = 1; n <= frames; ++n) {
        FrameHandle fh{};
        YyCaptureMeta meta{};
        const auto t0 = std::chrono::steady_clock::now();
        if (!dev.snapshot(channel, ic.captureWidth, ic.captureHeight, meta, fh)) {
            std::fprintf(stderr, "[lab] frame %d/%d: snapshot failed\n", n, frames);
            break;
        }
        ++okFrames;

        FrameMeta fm{};
        cv::Mat bgr;
        if (dev.pool().getMeta(fh, fm) && fm.bytesUsed > 0) {
            const void* data = dev.pool().map(fh);
            if (data) {
                cv::Mat raw(1, static_cast<int>(fm.bytesUsed), CV_8UC1, const_cast<void*>(data));
                if (fm.format == FrameFormat::JPEG) {
                    bgr = cv::imdecode(raw, cv::IMREAD_COLOR);
                } else if (fm.format == FrameFormat::BGR && fm.width > 0 && fm.height > 0) {
                    bgr = cv::Mat(fm.height, fm.width, CV_8UC3, const_cast<void*>(data)).clone();
                }
            }
        }

        std::vector<PersonDetection> dets;
        long long ms = 0;
        if (bgr.empty()) {
            std::fprintf(stderr, "[lab] frame %d/%d: decode failed (%u bytes)\n",
                         n, frames, static_cast<unsigned>(fm.bytesUsed));
        } else {
            if (bgr.cols != ic.captureWidth || bgr.rows != ic.captureHeight) {
                cv::Mat resized;
                cv::resize(bgr, resized, cv::Size(ic.captureWidth, ic.captureHeight));
                bgr = resized;
            }
            inspector.recognize(bgr, dets);
            ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                     std::chrono::steady_clock::now() - t0).count();
            totalDet += dets.size();
            for (const PersonDetection& d : dets) {
                if (d.cls == "head") ++headCount;
                else if (d.cls == "helmet") ++helmetCount;
                else if (d.cls == "fall") ++fallCount;
            }
            std::printf("[lab] frame %d/%d: %dx%d dets=%zu head=%d helmet=%d fall=%d "
                        "clarity=%.0f (%lldms)\n",
                        n, frames, bgr.cols, bgr.rows, dets.size(),
                        headCount, helmetCount, fallCount,
                        static_cast<double>(meta.clarity), ms);

            if (!dumpDir.empty()) {
                cv::Mat out = bgr.clone();
                for (const PersonDetection& d : dets) {
                    cv::rectangle(out, cv::Point(static_cast<int>(d.x1), static_cast<int>(d.y1)),
                                  cv::Point(static_cast<int>(d.x2), static_cast<int>(d.y2)),
                                  cv::Scalar(0, 255, 0), 2);
                }
                char name[128];
                std::snprintf(name, sizeof(name), "person_ch%d_%02d.jpg", channel, n);
                const std::string dst = (fs::path(dumpDir) / name).string();
                if (cv::imwrite(dst, out)) std::printf("[lab] dump -> %s\n", dst.c_str());
            }
        }
        dev.pool().release(fh);

        if (n < frames && intervalMs > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(intervalMs));
        }
    }

    const long long totalMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - tAll).count();
    std::printf("[lab] done: frames=%zu/%d dets=%zu head=%d helmet=%d fall=%d total=%lldms\n",
                okFrames, frames, totalDet, headCount, helmetCount, fallCount, totalMs);
    return okFrames == 0 ? 3 : 0;
}

