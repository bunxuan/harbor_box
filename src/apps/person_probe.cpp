// person_probe.cpp — 人员模型离线探针：按 JSON 配置加载模型，跑一目录图片，出结果
//
// 用法: iotbox_person_probe <person.json>
//
// 配置全部走 JSON（不写死路径/尺寸/阈值）：
// {
//   "capture_width": 960, "capture_height": 540,      // 与 Python 一致：先 resize 再推理
//   "image_dir": "...", "image_ext": ".png",
//   "dump_dir": "...", "dump_images": true,           // 可选：画绿框图 + results.json
//   "models": [
//     {"name":"head_helmet","path":"...","input":1280,"obj_threshold":0.6,
//      "nms_threshold":0.45,"score_threshold":0.75,"labels":["head","helmet"]},
//     {"name":"fall","path":"...","input":320,"obj_threshold":0.6,
//      "nms_threshold":0.45,"score_threshold":0.0,"keep_classes":[1],
//      "labels":["un_know","fall"]}
//   ]
// }
#include "iotbox/core/json.h"
#include "iotbox/person/person_inspector.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace iotbox;

namespace {

bool readText(const std::string& path, std::string& out, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { err = "open failed: " + path; return false; }
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string baseName(const std::string& p) {
    return fs::path(p).filename().string();
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <person.json>\n", argv[0]);
        return 2;
    }
    const std::string cfgPath = argv[1];

    std::string text, err;
    if (!readText(cfgPath, text, err)) {
        std::fprintf(stderr, "[probe] %s\n", err.c_str());
        return 1;
    }
    JsonPtr root = Json::parse(text);
    if (!root || !root->isObject()) {
        std::fprintf(stderr, "[probe] invalid json: %s\n", cfgPath.c_str());
        return 1;
    }

    PersonInspectorConfig ic;
    ic.captureWidth  = static_cast<int>(root->at("capture_width").asInt(960));
    ic.captureHeight = static_cast<int>(root->at("capture_height").asInt(540));

    Json& models = (*root)["models"];
    if (!models.isArray() || models.size() == 0) {
        std::fprintf(stderr, "[probe] models[] 为空\n");
        return 1;
    }
    for (std::size_t i = 0; i < models.size(); ++i) {
        Json& m = models[i];
        PersonModelSpec s;
        s.name = m.at("name").asString("model");
        s.path = m.at("path").asString("");
        s.input = static_cast<int>(m.at("input").asInt(0));
        s.objThreshold = static_cast<float>(m.at("obj_threshold").asNumber(0.6));
        s.nmsThreshold = static_cast<float>(m.at("nms_threshold").asNumber(0.45));
        s.scoreThreshold = static_cast<float>(m.at("score_threshold").asNumber(0.0));
        Json& keep = m["keep_classes"];
        for (std::size_t k = 0; k < keep.size(); ++k)
            s.keepClasses.push_back(static_cast<int>(keep[k].asInt(-1)));
        Json& labels = m["labels"];
        for (std::size_t k = 0; k < labels.size(); ++k)
            s.labels.push_back(labels[k].asString(""));
        if (s.path.empty()) {
            std::fprintf(stderr, "[probe] model %s 缺 path\n", s.name.c_str());
            return 1;
        }
        ic.models.push_back(std::move(s));
    }

    PersonInspector inspector;
    if (!inspector.load(ic, err)) {
        std::fprintf(stderr, "[probe] load failed: %s\n", err.c_str());
        return 1;
    }

    const std::string imageDir = root->at("image_dir").asString("");
    std::string ext = lower(root->at("image_ext").asString(".png"));
    const std::string dumpDir = root->at("dump_dir").asString("");
    const bool dumpImages = root->at("dump_images").asBool(false);

    if (imageDir.empty()) {
        std::fprintf(stderr, "[probe] image_dir 为空\n");
        return 1;
    }
    if (dumpImages && !dumpDir.empty()) fs::create_directories(dumpDir);

    std::vector<std::string> files;
    for (const auto& e : fs::directory_iterator(imageDir)) {
        if (!e.is_regular_file()) continue;
        if (lower(e.path().extension().string()) == ext) files.push_back(e.path().string());
    }
    std::sort(files.begin(), files.end());
    if (files.empty()) {
        std::fprintf(stderr, "[probe] %s 下没有 %s 文件\n", imageDir.c_str(), ext.c_str());
        return 1;
    }
    std::printf("[probe] images=%zu dir=%s\n", files.size(), imageDir.c_str());

    Json results = Json::array();
    std::size_t withDet = 0, totalDet = 0;
    const auto tAll = std::chrono::steady_clock::now();

    for (const std::string& f : files) {
        cv::Mat img = cv::imread(f, cv::IMREAD_COLOR);
        if (img.empty()) {
            std::printf("[probe] %s: decode failed\n", baseName(f).c_str());
            continue;
        }
        cv::Mat frame;
        if (img.cols != ic.captureWidth || img.rows != ic.captureHeight) {
            cv::resize(img, frame, cv::Size(ic.captureWidth, ic.captureHeight));
        } else {
            frame = img;
        }

        std::vector<PersonDetection> dets;
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = inspector.recognize(frame, dets);
        const long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - t0).count();
        if (!ok) {
            std::printf("[probe] %s: inference failed\n", baseName(f).c_str());
            continue;
        }

        int head = 0, helmet = 0, fall = 0;
        for (const PersonDetection& d : dets) {
            if (d.cls == "head") ++head;
            else if (d.cls == "helmet") ++helmet;
            else if (d.cls == "fall") ++fall;
        }
        std::printf("[probe] %s: %zu det(s) head=%d helmet=%d fall=%d (%lldms)\n",
                    baseName(f).c_str(), dets.size(), head, helmet, fall, ms);

        if (!dets.empty()) { ++withDet; totalDet += dets.size(); }

        Json item = Json::object();
        item["image"] = Json(baseName(f));
        item["width"] = Json(frame.cols);
        item["height"] = Json(frame.rows);
        Json arr = Json::array();
        for (const PersonDetection& d : dets) {
            Json o = Json::object();
            o["model"] = Json(d.model);
            o["cls"] = Json(d.cls);
            o["score"] = Json(static_cast<double>(d.score));
            o["box"] = Json::array();
            o["box"].push_back(Json(static_cast<double>(d.x1)));
            o["box"].push_back(Json(static_cast<double>(d.y1)));
            o["box"].push_back(Json(static_cast<double>(d.x2)));
            o["box"].push_back(Json(static_cast<double>(d.y2)));
            arr.push_back(o);
        }
        item["detections"] = arr;
        results.push_back(item);

        if (dumpImages && !dumpDir.empty()) {
            cv::Mat out = frame.clone();
            for (const PersonDetection& d : dets) {
                cv::rectangle(out, cv::Point(static_cast<int>(d.x1), static_cast<int>(d.y1)),
                              cv::Point(static_cast<int>(d.x2), static_cast<int>(d.y2)),
                              cv::Scalar(0, 255, 0), 2);
            }
            const std::string dst = (fs::path(dumpDir) / (baseName(f) + ".jpg")).string();
            cv::imwrite(dst, out);
        }
    }

    const long long totalMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - tAll).count();
    std::printf("[probe] done: images=%zu with_det=%zu dets=%zu avg=%.1fms total=%lldms\n",
                files.size(), withDet, totalDet,
                files.empty() ? 0.0 : static_cast<double>(totalMs) / static_cast<double>(files.size()),
                totalMs);

    if (!dumpDir.empty()) {
        fs::create_directories(dumpDir);
        const std::string outPath = (fs::path(dumpDir) / "results.json").string();
        std::ofstream f(outPath, std::ios::binary);
        if (f) {
            f << results.dump();
            std::printf("[probe] results -> %s\n", outPath.c_str());
        }
    }
    return 0;
}

