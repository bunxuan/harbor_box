// app_config.h — 生产配置的统一 JSON 装载入口
//
// 目录里四个文件各司其职，但只暴露一个入口：
//   config.json      主配置：NVR/MQTT/抓图尺寸/报告地址；可选 *_config 指向其它文件
//   camera.json      业务通道 -> 本地 NVR 通道映射
//   model.json       RKNN 模型路径与平台
//   calibration.json 365 条业务标定（channelSn/presetSn/busId/ROI/standardImg）
//
// 默认文件名与 Python inspection/resources 一致，所以生产现场不需要改文件结构；
// 需要换路径时在 config.json 里加：
//   "camera_config": "camera.json",
//   "model_config": "model.json",
//   "calibration_config": "calibration.json",
//   "standard_dir": "standard"
//
// 所有路径都相对 config.json 所在目录解析；绝对路径原样使用。
#ifndef IOTBOX_APP_CONFIG_H
#define IOTBOX_APP_CONFIG_H

#include "iotbox/business/inspection_judge.h"
#include "iotbox/core/json.h"

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

namespace iotbox {

// calibration.json 一条记录 + 已解析出的本地通道
struct AppCalibration {
    std::string name;
    std::string deviceSn;
    std::string channelSn;
    int         localChannel = 0;
    YyCalibration cal;              // type/ROI/range/replaceText/standardImg/presetSn/busId
};

struct AppConfig {
    // 文件与目录
    std::string configPath;
    std::string baseDir;
    std::string cameraPath;
    std::string modelPath;
    std::string calibrationPath;
    std::string standardRoot;
    JsonPtr     configJson;         // 原始 Json，供 PresentationLayer::init 使用
    JsonPtr     cameraJson;
    JsonPtr     modelJson;
    JsonPtr     calibrationJson;

    // config.json
    std::string token;
    std::string sip;
    std::string mqttHost;
    std::string mqttUsername;
    std::string mqttPassword;
    int         mqttPort = 1883;
    std::string nvrIp;
    std::string nvrUsername;
    std::string nvrPassword;
    std::string notifyUrl;
    // Snapshot 抓图上传地址（空 = 不上传）：POST multipart，字段 image/channel/preset_sn/capture_time
    std::string snapshotUploadUrl;
    // 静默检测上传地址（同上，接口多一个 result_text）
    std::string silentUploadUrl;
    // 静默检测双阈值：>= 低阈值传我们的检测服务(/silent/upload)，>= 高阈值照常上报永耀。
    //   两个条件独立判断；默认 0.1 / 0.6，可在 config.json 里改。
    float       confidenceLowThreshold  = 0.1f;
    float       confidenceHighThreshold = 0.6f;
    std::string mqttTopic;          // /mengbian/intelligent/<sip>
    // 日志落盘(可选): 空 = 只控制台; 相对路径按 config 目录解析
    std::string logFile;
    std::size_t logMaxBytes = 10u * 1024 * 1024;
    int         logBackups = 3;
    int         captureWidth = 960;
    int         captureHeight = 540;
    int         dwellMs = 10000;
    int         maxRetries = 3;
    float       clarityThreshold = 120.f;
    int         poolSlots = 24;
    std::size_t frameBytes = 512 * 1024;
    bool        synthetic = false;

    // model.json
    std::string meterModel;
    std::string pointerModel;
    std::string boxOpenModel;
    std::string brokenGlassModel;
    std::string platform = "rk3588";
    int         meterInput = 1280;
    int         boxInput = 640;
    float       objThreshold = 0.25f;
    float       nmsThreshold = 0.45f;

    // camera.json
    std::unordered_map<std::string, int> cameraChannels;   // businessChannel -> local channel

    // calibration.json（只保留 camera.json 能映射到本地通道的记录）
    std::vector<AppCalibration> calibrations;

    // 业务通道 -> 本地通道；找不到时按 channelSn 尾号兜底，仍失败返回 0
    int localChannelOf(const std::string& channelSn) const;
    // standardImg 标签 -> 完整标准图路径；空标签返回空串
    std::string standardPathOf(const std::string& standardImg) const;
};

// 读 config.json 并递归装载 camera/model/calibration；
// 失败时 err 带具体文件和字段，out 不应继续使用。
bool loadAppConfig(const std::string& configPath, AppConfig& out, std::string& err);

} // namespace iotbox

#endif // IOTBOX_APP_CONFIG_H
