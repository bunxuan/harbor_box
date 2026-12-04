// offset_probe.cpp — 单张标准图/抓图的 ECC 平移探针
//
// 用法:
//   iotbox_offset_probe <standard-image> <capture-image> [--json]
//
// 目的: 在板端独立验证 Python image_utility.py::get_img_offset 的数值和符号。
// 实际 ECC 实现复用 iotbox/ecc_offset.h，避免探针和采集链路各写一份算法。
#include "iotbox/vision/ecc_offset.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {

std::vector<unsigned char> readBytes(const std::string& path, bool& ok) {
    ok = false;
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)),
                                     std::istreambuf_iterator<char>());
    ok = !bytes.empty();
    return bytes;
}

cv::Mat decodeColor(const std::string& path, bool& ok) {
    bool readOk = false;
    const std::vector<unsigned char> bytes = readBytes(path, readOk);
    if (!readOk) return {};
    cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8UC1,
                const_cast<unsigned char*>(bytes.data()));
    cv::Mat img = cv::imdecode(raw, cv::IMREAD_COLOR);
    ok = !img.empty();
    return img;
}

void printUsage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s <standard-image> <capture-image> [--json]\n",
                 argv0);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        printUsage(argv[0]);
        return 1;
    }
    const bool json = argc > 3 && std::strcmp(argv[3], "--json") == 0;
    const std::string stdPath = argv[1];
    const std::string capPath = argv[2];

    bool ok = false;
    cv::Mat stdBgr = decodeColor(stdPath, ok);
    if (!ok) {
        std::fprintf(stderr, "[offset_probe] cannot decode standard: %s\n", stdPath.c_str());
        return 2;
    }
    cv::Mat capBgr = decodeColor(capPath, ok);
    if (!ok) {
        std::fprintf(stderr, "[offset_probe] cannot decode capture: %s\n", capPath.c_str());
        return 2;
    }

    if (capBgr.size() != stdBgr.size()) {
        std::fprintf(stderr,
                     "[offset_probe] capture %dx%d != standard %dx%d, resize capture\n",
                     capBgr.cols, capBgr.rows, stdBgr.cols, stdBgr.rows);
        cv::resize(capBgr, capBgr, stdBgr.size(), 0, 0, cv::INTER_LINEAR);
    }

    float dx = 0.f, dy = 0.f;
    double cc = 0.0;
    std::string err;
    const bool eccOk = iotbox::computeEccOffset(stdBgr, capBgr, dx, dy, &cc, &err);
    if (!eccOk) {
        std::fprintf(stderr, "[offset_probe] ECC failed: %s\n", err.c_str());
    }

    if (json) {
        std::printf("{\"ok\":%s,\"cc\":%.8f,\"dx\":%.4f,\"dy\":%.4f,"
                    "\"standard_width\":%d,\"standard_height\":%d}\n",
                    eccOk ? "true" : "false", cc, dx, dy,
                    stdBgr.cols, stdBgr.rows);
    } else {
        std::printf("standard: %s (%dx%d)\n", stdPath.c_str(), stdBgr.cols, stdBgr.rows);
        std::printf("capture : %s (%dx%d)\n", capPath.c_str(), capBgr.cols, capBgr.rows);
        std::printf("scale=0.5 crop=[12%%,85%%) gauss=5 criteria=(500,1e-8)\n");
        std::printf("cc=%.8f\n", cc);
        std::printf("dx=%.4f dy=%.4f\n", dx, dy);
    }

    return eccOk ? 0 : 4;
}
