// inspection_assembly.cpp — 见 .h: inspect/lab 共用的装配实现
#include "inspection_assembly.h"

#include "iotbox/core/logx.h"
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
#include "iotbox/vision/ecc_offset.h"
#endif
#ifdef IOTBOX_ASSEMBLY_WITH_RKNN
#include "iotbox/business/inspection/rknn_inspector.h"
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace iotbox {
namespace apps {
namespace {

PlatformId parsePlatform(const std::string& p) {
    if (p == "rk3568") return PlatformId::RK3568;
    if (p == "rk3576") return PlatformId::RK3576;
    if (p == "rk3588") return PlatformId::RK3588;
    return PlatformId::GENERIC;
}

// 仅 Mock 用：把标定类型映射成判定器认识的类别名
const char* mockClassOf(int type) {
    switch (type) {
        case 1: return "YiBiao";
        case 2: return "YaBanON";
        case 3: return "DengON";
        case 4: return "box_open";
        case 5: return "broken";
        default: return "DengON";
    }
}

}  // namespace

InspectionAssembly::InspectionAssembly() = default;
InspectionAssembly::~InspectionAssembly() = default;

bool InspectionAssembly::build(const AssemblyOptions& opt, std::string& err) {
    // —— 1) 统一配置 ——
    if (!loadAppConfig(opt.configPath, cfg, err)) return false;
    if (opt.synthetic) cfg.synthetic = true;
    if (cfg.synthetic && opt.wantRknn) {
        err = "synthetic 帧不是 JPEG/BGR，喂不了 RKNN";
        return false;
    }
    if (!cfg.synthetic) {
        if (cfg.nvrIp.empty()) {
            err = "nvr_ip empty";
            return false;
        }
        if (cfg.nvrPassword.empty() || cfg.nvrPassword == "CHANGE_ME") {
            err = "nvr_password not set";
            return false;
        }
    }
    logx::info("", "[assembly] config=%s platform=%s", cfg.configPath.c_str(), cfg.platform.c_str());
    logx::info("", "[assembly] nvr=%s capture=%dx%d dwell=%dms retries=%d clarity=%.1f",
               cfg.nvrIp.c_str(), cfg.captureWidth, cfg.captureHeight, cfg.dwellMs,
               cfg.maxRetries, static_cast<double>(cfg.clarityThreshold));
    logx::info("", "[assembly] calibration=%zu points, camera map=%zu, standard=%s",
               cfg.calibrations.size(), cfg.cameraChannels.size(), cfg.standardRoot.c_str());

    // —— 2) 通道：单通道(lab) 或 全通道(inspect) ——
    const bool single = (opt.onlyChannel > 0 || opt.autoSingleChannel);
    int ch0 = 1;
    if (opt.onlyChannel > 0) {
        ch0 = opt.onlyChannel;
    } else if (opt.autoSingleChannel) {
        int minCh = 0;
        for (const auto& kv : cfg.cameraChannels) {
            if (minCh == 0 || kv.second < minCh) minCh = kv.second;
        }
        ch0 = minCh > 0 ? minCh : 1;
    }
    this->channel = ch0;

    // —— 3) 设备：一个 NvrDevice + 设备/控制服务 ——
    nvrHttp.reset(new CurlCliNvrHttpClient(cfg.nvrUsername, cfg.nvrPassword, 10));
    nvrOwned.reset(new NvrDevice(static_cast<std::uint32_t>(cfg.poolSlots), cfg.frameBytes));
    cam = nvrOwned.get();
    if (!cfg.synthetic) {
        cam->setHttpClient(nvrHttp.get());
        cam->configureNvr(cfg.nvrIp, cfg.nvrUsername, cfg.nvrPassword, ch0,
                          cfg.captureWidth, cfg.captureHeight);
    }
    DeviceConfig dc;
    dc.id   = opt.deviceId;
    dc.name = opt.deviceName;
    cam->open(dc);
    devices.registerDevice(std::move(nvrOwned));
    control.attach(&devices);

    // 启动自检：Python main.py 是先 get_channels() 轮询到相机上线才开 MQTT。
    //   这里用一次「抓一帧」探活（等价：NVR 的 ISAPI 能应答），失败按 5s×5 重试，
    //   避免板子上电顺序不一致时进程直接空转或退出。
    if (!cfg.synthetic && cam) {
        constexpr int kProbes = 5;
        bool alive = false;
        for (int i = 0; i < kProbes && !alive; ++i) {
            YyCaptureMeta probeMeta;
            FrameHandle probeFh{};
            if (cam->snapshot(ch0, cfg.captureWidth, cfg.captureHeight, probeMeta, probeFh)) {
                cam->pool().release(probeFh);
                alive = true;
                logx::info("assembly", "nvr %s ready (probe %d/%d)",
                           cfg.nvrIp.c_str(), i + 1, kProbes);
            } else if (i + 1 < kProbes) {
                logx::warn("assembly", "nvr %s not ready (%d/%d), retry in 5s",
                           cfg.nvrIp.c_str(), i + 1, kProbes);
                std::this_thread::sleep_for(std::chrono::seconds(5));
            }
        }
        if (!alive) {
            err = "nvr 未就绪: " + cfg.nvrIp + "（探活 5 次均失败）";
            return false;
        }
    }

    // —— 4) 运行时 + 编排器 ——
    DefaultProfileProvider prof;
    ps = prof.forPlatform(parsePlatform(cfg.platform));
    if (opt.wantRknn) ps.detect.thread.initThreads = 1;   // RKNN context 单线程
    rt.init(ps);

    orch.configure(ps.orchestrator);
    orch.init(rt);
    orch.attach(rt, &devices, &bus, &control);
    // 报告单元复用编排者档位(单线程、REJECT)；报告请求带帧所有权，不静默丢。
    reportUnit.configure(ps.orchestrator);
    reportUnit.init(rt);
    reportUnit.attachBus(&bus);
    reportUnit.attachUploadWorker(&uploadWorker);
    orch.setReportUnit(&reportUnit);
    orch.setReportToken(opt.reportToken.empty() ? cfg.token : opt.reportToken);
    orch.setStandardRoot(cfg.standardRoot);
    for (const auto& kv : cfg.cameraChannels) orch.setChannelMap(kv.first, kv.second);

    // 单通道只接本通道的点；全通道接全部
    std::size_t skipped = 0;
    usedPoints = 0;
    for (const auto& c : cfg.calibrations) {
        if (single && c.localChannel != ch0) { ++skipped; continue; }
        orch.setCalibration(single ? ch0 : c.localChannel, c.cal.busId, c.cal);
        ++usedPoints;
    }
    if (single) {
        logx::info("", "[assembly] 标定: 通道 %d 有 %zu 个点, 其他通道跳过 %zu 个",
                   ch0, usedPoints, skipped);
        if (usedPoints == 0) {
            err = "no calibration point for channel " + std::to_string(ch0);
            return false;
        }
    }

    // —— 5) 推理实现 ——
    if (opt.wantRknn) {
#ifdef IOTBOX_ASSEMBLY_WITH_RKNN
        rknn.reset(new RknnInspector());
        RknnInspectorConfig ic;
        ic.meterModel       = cfg.meterModel;
        ic.pointerModel     = cfg.pointerModel;
        ic.boxOpenModel     = cfg.boxOpenModel;
        ic.brokenGlassModel = cfg.brokenGlassModel;
        ic.meterInput       = cfg.meterInput;
        ic.boxInput         = cfg.boxInput;
        ic.objThreshold     = cfg.objThreshold;
        ic.nmsThreshold     = cfg.nmsThreshold;
        if (!rknn->load(ic, err)) {
            err = "RKNN load failed: " + err;
            return false;
        }
        inspector = rknn.get();
        logx::info("", "[assembly] inspector=RKNN meter=%s pointer=%s",
                   cfg.meterModel.c_str(), cfg.pointerModel.c_str());
#else
        err = "wantRknn 需要 OpenCV+RKNN 构建（iotbox_rknn）";
        return false;
#endif
    } else if (opt.wantMock) {
        // Mock: 框直接取标定 ROI、score=0.95，判定必命中，只验链路不验模型
        std::unordered_map<int, std::vector<YyRecognition>> scenes;
        for (const auto& c : cfg.calibrations) {
            if (single && c.localChannel != ch0) continue;
            YyRecognition r;
            r.cls   = mockClassOf(c.cal.type);
            r.score = 0.95f;
            r.x1 = c.cal.x1; r.y1 = c.cal.y1;
            r.x2 = c.cal.x2; r.y2 = c.cal.y2;
            r.angle = (c.cal.type == 1) ? 45.f : 0.f;
            scenes[c.cal.presetSn].push_back(r);
        }
        for (const auto& kv : scenes) mock.setScene(kv.first, kv.second);
        inspector = &mock;
        logx::info("", "[assembly] inspector=MOCK（框=标定 ROI 原样，score=0.95，只验链路）");
    } else {
        err = "no inspector selected (wantRknn=false 且 wantMock=false)";
        return false;
    }
    // 路线展开前按推理实现的实际模型能力过滤标定点，避免无模型类型被当成“未检出”上报。
    if (inspector) {
        orch.setSupportedTypes(inspector->supportedTypeMask());
        logx::info("", "[assembly] supported types=%s (mask=0x%x)",
                   InspectionJudge::maskToString(inspector->supportedTypeMask()).c_str(),
                   inspector->supportedTypeMask());
    }

    // —— 6) ECC 偏移 ——
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
    ecc.reset(new EccOffsetEstimator());
    offset = ecc.get();
    logx::info("", "[assembly] offset=ECC standardRoot=%s", cfg.standardRoot.c_str());
#else
    offset = nullptr;
    logx::info("", "[assembly] offset=DISABLED（本次构建无 OpenCV）：dx/dy 固定 0");
#endif

    // —— 7) 采图时序参数 ——
    hik.nvrIp            = cfg.nvrIp;
    hik.username         = cfg.nvrUsername;
    hik.password         = cfg.nvrPassword;
    hik.captureWidth     = cfg.captureWidth;
    hik.captureHeight    = cfg.captureHeight;
    hik.dwellMs          = cfg.synthetic ? 20 : cfg.dwellMs;
    hik.maxRetries       = cfg.maxRetries;
    hik.clarityThreshold = cfg.clarityThreshold;

    // —— 8) 采图/推理单元 ——
    std::vector<int> chans;
    if (single) {
        chans.push_back(ch0);
    } else {
        int maxLocal = 1;
        for (const auto& kv : cfg.cameraChannels) maxLocal = std::max(maxLocal, kv.second);
        for (const auto& c : cfg.calibrations) maxLocal = std::max(maxLocal, c.localChannel);
        for (int ch = 1; ch <= maxLocal; ++ch) chans.push_back(ch);
    }
    std::map<int, YyCaptureUnit*> capByChannel;
    for (const int ch : chans) {
        auto c = std::make_unique<YyCaptureUnit>();
        c->configure(ps.stream);
        c->init(rt);
        c->attach(&devices, &control, dc.id, &cam->pool(), hik, &orch, offset,
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
                  &clarity
#else
                  nullptr
#endif
        );
        capByChannel[ch] = c.get();
        caps.push_back(std::move(c));
    }

    inf.reset(new YyInferUnit());
    inf->configure(ps.detect);
    inf->init(rt);
    inf->attach(&cam->pool(), inspector, &orch);
    orch.attachInspectionUnits(capByChannel, inf.get());   // 按实际本地通道号绑定(单通道 2/3 不再是通道 1)

    // —— 9) 抓图上传：始终创建，任务级 upload_url 优先；未配默认地址时由任务地址决定是否发 ——
    //    一个执行器两个出口：任务没带 upload_url 时按接口形态回落下面两个默认地址。
    if (opt.dryRun) uploader.reset(new RecordingImageUploader());
    else            uploader.reset(new CurlCliImageUploader());
    uploadWorker.setUploader(uploader.get());
    orch.setUploadDefaults(cfg.snapshotUploadUrl, cfg.silentUploadUrl);
    logx::info("", "[assembly] image upload=%s inspection=%s silent=%s",
               opt.dryRun ? "recording" : "curl",
               cfg.snapshotUploadUrl.c_str(), cfg.silentUploadUrl.c_str());
    // 静默检测双阈值：>= low 传我们的检测服务，>= high 照常上报永耀（config.json 可改）
    orch.setConfidenceThresholds(cfg.confidenceLowThreshold, cfg.confidenceHighThreshold);
    logx::info("", "[assembly] confidence thresholds: low=%.2f (silent) high=%.2f (yongyao)",
               static_cast<double>(cfg.confidenceLowThreshold),
               static_cast<double>(cfg.confidenceHighThreshold));

    // —— 10) 观测注册：只登记只读指标源，由入口周期/收尾时拉取快照输出 ——
    metrics.clear();
    metrics.add("orchestrator", &orch);
    metrics.add("report", &reportUnit);
    metrics.add("upload", &uploadWorker);
    if (inf) metrics.add("infer", inf.get());
    for (std::size_t i = 0; i < caps.size(); ++i) {
        std::string name = "capture";
        if (i < chans.size()) name += "-" + std::to_string(chans[i]);
        metrics.add(name, caps[i].get());
    }
    return true;
}

void InspectionAssembly::logMetrics(const char* tag) const {
    std::string text = metrics.format();
    text += formatHardwareMetrics(hardwareSampler.sample());
    logx::info(tag ? tag : "metrics", "%s", text.c_str());
}

}  // namespace apps
}  // namespace iotbox
