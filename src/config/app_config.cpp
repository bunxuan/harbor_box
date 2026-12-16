// app_config.cpp — 一个入口装载 config.json + camera.json + model.json + calibration.json
#include "iotbox/config/app_config.h"
#include "iotbox/core/logx.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

namespace iotbox {
namespace {

std::string readText(const std::string& path, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        err = "cannot open " + path;
        return {};
    }
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

std::string dirOf(const std::string& path) {
    const std::size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? std::string(".") : path.substr(0, p);
}

bool isAbsolutePath(const std::string& p) {
    if (p.empty()) return false;
    if (p.front() == '/' || p.front() == '\\') return true;
    // Windows drive: C:\ / C:/
    return p.size() >= 3 && std::isalpha(static_cast<unsigned char>(p[0])) &&
           p[1] == ':' && (p[2] == '/' || p[2] == '\\');
}

std::string joinPath(const std::string& base, const std::string& rel) {
    if (rel.empty()) return base;
    if (isAbsolutePath(rel)) return rel;
    if (base.empty()) return rel;
    const char tail = base.back();
    return base + ((tail == '/' || tail == '\\') ? "" : "/") + rel;
}

std::string jsonString(const Json& j, const char* key, const std::string& def = "") {
    return j.at(key).asString(def);
}

int jsonInt(const Json& j, const char* key, int def) {
    return static_cast<int>(j.at(key).asInt(def));
}

float jsonNumber(const Json& j, const char* key, float def) {
    return static_cast<float>(j.at(key).asNumber(def));
}

bool parseJsonFile(const std::string& path, JsonPtr& out, std::string& err) {
    const std::string text = readText(path, err);
    if (text.empty()) {
        if (err.empty()) err = "empty json: " + path;
        return false;
    }
    out = Json::parse(text);
    if (!out) {
        err = "bad json: " + path;
        return false;
    }
    return true;
}

} // namespace

int AppConfig::localChannelOf(const std::string& channelSn) const {
    const auto it = cameraChannels.find(channelSn);
    if (it != cameraChannels.end()) return it->second;
    // 与 replay 一致：没有 camera.json 映射时按 340200...000N 尾号兜底。
    if (channelSn.size() >= 4) {
        try {
            const int n = std::stoi(channelSn.substr(channelSn.size() - 4));
            if (n >= 1 && n <= 8) return n;
        } catch (...) {}
    }
    return 0;
}

std::string AppConfig::standardPathOf(const std::string& standardImg) const {
    if (standardImg.empty()) return {};
    return joinPath(standardRoot, standardImg);
}

bool loadAppConfig(const std::string& configPath, AppConfig& out, std::string& err) {
    out = AppConfig{};
    out.configPath = configPath;
    out.baseDir = dirOf(configPath);

    if (!parseJsonFile(configPath, out.configJson, err)) return false;
    if (!out.configJson->isObject()) {
        err = "config.json must be an object: " + configPath;
        return false;
    }

    // —— 主配置 ——
    const Json& main = *out.configJson;
    out.token         = jsonString(main, "token");
    out.sip           = jsonString(main, "sip");
    out.mqttHost      = jsonString(main, "mqtt_ip");
    out.mqttUsername  = jsonString(main, "mqtt_username");
    out.mqttPassword  = jsonString(main, "mqtt_password");
    out.mqttPort      = jsonInt(main, "mqtt_port", 1883);
    out.logFile       = jsonString(main, "log_file");
    if (!out.logFile.empty()) out.logFile = joinPath(out.baseDir, out.logFile);
    out.logMaxBytes   = static_cast<std::size_t>(std::max(1, jsonInt(main, "log_max_mb", 10))
                                                 * 1024 * 1024);
    out.logBackups    = std::max(0, jsonInt(main, "log_backups", 3));
    out.nvrIp         = jsonString(main, "nvr_ip");
    out.nvrUsername   = jsonString(main, "nvr_username");
    out.nvrPassword   = jsonString(main, "nvr_password");
    out.notifyUrl     = jsonString(main, "notify_url");
    out.snapshotUploadUrl = jsonString(main, "snapshot_upload_url");
    out.silentUploadUrl   = jsonString(main, "silent_upload_url");
    out.confidenceLowThreshold  = jsonNumber(main, "confidence_low_threshold", 0.1f);
    out.confidenceHighThreshold = jsonNumber(main, "confidence_high_threshold", 0.6f);
    out.captureWidth  = jsonInt(main, "nvr_capture_width", 960);
    out.captureHeight = jsonInt(main, "nvr_capture_height", 540);
    out.dwellMs       = jsonInt(main, "dwell_ms", 10000);
    out.maxRetries    = std::max(1, jsonInt(main, "max_retries", 3));
    out.clarityThreshold = jsonNumber(main, "clarity_threshold", 120.0f);
    out.poolSlots     = std::max(1, jsonInt(main, "frame_pool_slots", 24));
    out.frameBytes    = static_cast<std::size_t>(
                            std::max<std::int64_t>(1024, main.at("frame_pool_bytes").asInt(512 * 1024)));
    out.synthetic     = main.at("nvr_synthetic").asBool(false);

    const std::string cameraRel = jsonString(main, "camera_config", "camera.json");
    const std::string modelRel  = jsonString(main, "model_config", "model.json");
    const std::string calRel    = jsonString(main, "calibration_config", "calibration.json");
    const std::string stdRel    = jsonString(main, "standard_dir", "standard");
    out.cameraPath      = joinPath(out.baseDir, cameraRel);
    out.modelPath       = joinPath(out.baseDir, modelRel);
    out.calibrationPath = joinPath(out.baseDir, calRel);
    out.standardRoot    = joinPath(out.baseDir, stdRel);

    // 兼容 Python 的 inspection/resources/config.json：它的标准图实际在
    // inspection/standard（上一级），而不是 resources/standard。
    std::error_code ec;
    if (!std::filesystem::exists(out.standardRoot, ec)) {
        const std::string parentStandard = joinPath(dirOf(out.baseDir), stdRel);
        if (std::filesystem::exists(parentStandard, ec)) {
            logx::warn("", "[config] standard fallback: %s -> %s\n",
                         out.standardRoot.c_str(), parentStandard.c_str());
            out.standardRoot = parentStandard;
        }
    }

    // MQTT 订阅主题与 Python 版保持一致；config.json 可显式覆盖。
    out.mqttTopic = jsonString(main, "mqtt_topic");
    if (out.mqttTopic.empty() && !out.sip.empty()) {
        out.mqttTopic = "/mengbian/intelligent/" + out.sip;
    }

    // —— camera.json：业务通道 -> 本地 NVR 通道 ——
    if (!parseJsonFile(out.cameraPath, out.cameraJson, err)) return false;
    if (!out.cameraJson->isArray()) {
        err = "camera.json must be an array: " + out.cameraPath;
        return false;
    }
    for (std::size_t i = 0; i < out.cameraJson->size(); ++i) {
        const Json& e = (*out.cameraJson)[i];
        const std::string ch = jsonString(e, "businessChannel");
        const int local = jsonInt(e, "channel", 0);
        if (ch.empty() || local <= 0) {
            err = "camera.json entry " + std::to_string(i) +
                  " needs businessChannel and channel > 0";
            return false;
        }
        out.cameraChannels[ch] = local;
    }
    if (out.cameraChannels.empty()) {
        err = "camera.json has no valid channel mapping: " + out.cameraPath;
        return false;
    }

    // —— model.json ——
    if (!parseJsonFile(out.modelPath, out.modelJson, err)) return false;
    if (!out.modelJson->isObject()) {
        err = "model.json must be an object: " + out.modelPath;
        return false;
    }
    const Json& mj = *out.modelJson;
    const auto resolveModel = [&](const std::string& p) {
        return p.empty() ? p : joinPath(out.baseDir, p);
    };
    out.meterModel       = resolveModel(jsonString(mj, "meter_model_path"));
    out.pointerModel     = resolveModel(jsonString(mj, "meter_pointer_model_path"));
    out.boxOpenModel     = resolveModel(jsonString(mj, "box_open_model_path"));
    out.brokenGlassModel = resolveModel(jsonString(mj, "broken_glass_model_path"));
    out.platform         = jsonString(mj, "platform", "rk3588");
    out.meterInput       = jsonInt(mj, "meter_input", 1280);
    out.boxInput         = jsonInt(mj, "box_input", 640);
    out.objThreshold     = jsonNumber(mj, "obj_threshold", 0.25f);
    out.nmsThreshold     = jsonNumber(mj, "nms_threshold", 0.45f);
    if (out.meterModel.empty()) {
        err = "model.json missing meter_model_path: " + out.modelPath;
        return false;
    }

    // —— calibration.json：365 条业务点 ——
    if (!parseJsonFile(out.calibrationPath, out.calibrationJson, err)) return false;
    if (!out.calibrationJson->isArray()) {
        err = "calibration.json must be an array: " + out.calibrationPath;
        return false;
    }
    std::size_t skipped = 0;
    for (std::size_t i = 0; i < out.calibrationJson->size(); ++i) {
        const Json& cj = (*out.calibrationJson)[i];
        AppCalibration c;
        c.name       = jsonString(cj, "name");
        c.deviceSn   = jsonString(cj, "deviceSn");
        c.channelSn  = jsonString(cj, "channelSn");
        c.cal.type   = jsonInt(cj, "type", 0);
        c.cal.x1     = jsonNumber(cj, "x1", 0);
        c.cal.y1     = jsonNumber(cj, "y1", 0);
        c.cal.x2     = jsonNumber(cj, "x2", 0);
        c.cal.y2     = jsonNumber(cj, "y2", 0);
        c.cal.range  = jsonNumber(cj, "range", 0);
        c.cal.replaceText = jsonString(cj, "replaceText");
        c.cal.standardImg = jsonString(cj, "standardImg");
        c.cal.presetSn = jsonInt(cj, "presetSn", 0);
        c.cal.busId    = jsonInt(cj, "busId", c.cal.presetSn);
        c.localChannel = out.localChannelOf(c.channelSn);
        if (c.channelSn.empty() || c.cal.presetSn <= 0 || c.cal.busId <= 0 || c.localChannel <= 0) {
            ++skipped;
            continue;
        }
        out.calibrations.push_back(std::move(c));
    }
    if (out.calibrations.empty()) {
        err = "calibration.json has no usable point (camera mapping/tail fallback failed): " +
              out.calibrationPath;
        return false;
    }
    if (skipped > 0) {
        logx::warn("",
                     "[config] calibration skipped %zu record(s) with unknown channel/preset\n",
                     skipped);
    }

    return true;
}

} // namespace iotbox
