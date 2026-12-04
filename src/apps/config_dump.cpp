// config_dump.cpp — 只验证统一 JSON 装载，不启动设备/线程
//
//   iotbox_config_dump <config.json>
//
// 输出会刻意只打印摘要，避免把 token/password 等敏感字段打到日志。
#include "iotbox/config/app_config.h"

#include <cstdio>

using namespace iotbox;

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <config.json>\n", argv[0]);
        return 2;
    }
    AppConfig cfg;
    std::string err;
    if (!loadAppConfig(argv[1], cfg, err)) {
        std::fprintf(stderr, "[config] load failed: %s\n", err.c_str());
        return 1;
    }

    std::printf("config      : %s\n", cfg.configPath.c_str());
    std::printf("camera      : %s (%zu mapping)\n", cfg.cameraPath.c_str(), cfg.cameraChannels.size());
    std::printf("model       : %s (platform=%s)\n", cfg.modelPath.c_str(), cfg.platform.c_str());
    std::printf("calibration : %s (%zu usable point)\n", cfg.calibrationPath.c_str(),
                cfg.calibrations.size());
    std::printf("standard    : %s\n", cfg.standardRoot.c_str());
    std::printf("mqtt        : %s:%d topic=%s\n", cfg.mqttHost.c_str(), cfg.mqttPort,
                cfg.mqttTopic.c_str());
    std::printf("nvr         : %s capture=%dx%d dwell=%dms retries=%d clarity=%.1f\n",
                cfg.nvrIp.c_str(), cfg.captureWidth, cfg.captureHeight,
                cfg.dwellMs, cfg.maxRetries, static_cast<double>(cfg.clarityThreshold));
    std::printf("model paths : meter=%s pointer=%s\n",
                cfg.meterModel.c_str(), cfg.pointerModel.c_str());
    std::printf("              box=%s glass=%s\n",
                cfg.boxOpenModel.c_str(), cfg.brokenGlassModel.c_str());

    int shown = 0;
    for (const auto& c : cfg.calibrations) {
        if (c.localChannel != 1 || shown >= 3) continue;
        std::printf("  ch=%d preset=%d bus=%d type=%d name=%s standard=%s\n",
                    c.localChannel, c.cal.presetSn, c.cal.busId, c.cal.type,
                    c.name.c_str(), c.cal.standardImg.c_str());
        ++shown;
    }
    return 0;
}
