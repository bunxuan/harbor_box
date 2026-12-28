// inspection_assembly.h — inspect / lab 两个入口共用的巡检装配
//
// 只做"把 config.json 变成可跑的对象图"：NvrDevice -> Runtime/Orchestrator ->
// Inspector -> 采图/推理单元。报告出口、任务来源(MQTT/文件)、启动与收尾仍由入口自己决定，
// 因为 lab 只打印、inspect 走 HTTP/MQTT，这部分差异不该塞进装配。
#ifndef IOTBOX_APPS_INSPECTION_ASSEMBLY_H
#define IOTBOX_APPS_INSPECTION_ASSEMBLY_H

#include "iotbox/config/app_config.h"
#include "iotbox/core/hardware_metrics.h"
#include "iotbox/core/runtime.h"
#include "iotbox/driver/driver.h"
#include "iotbox/business/business.h"
#include "iotbox/presentation/presentation.h"   // MessageBus / CurlCli*: 装配根才需要实现, 业务层不需要
#include "iotbox/vision/clarity.h"
#include "iotbox/vision/report_image.h"

#include <memory>
#include <string>
#include <vector>

namespace iotbox {

class RknnInspector;        // 仅 IOTBOX_ASSEMBLY_WITH_RKNN 构建时实例化
class EccOffsetEstimator;   // 仅 IOTBOX_ASSEMBLY_WITH_ECC 构建时实例化

namespace apps {

struct AssemblyOptions {
    std::string configPath;
    bool synthetic = false;          // lab --synthetic: 合成帧, 不接 NVR
    bool wantRknn  = true;           // 真 RKNN; false 则走 Mock
    bool wantMock  = false;          // MockInspector(框=标定 ROI, 只验链路)
    int  onlyChannel = 0;            // >0: 只装这一路; 0: 全通道(inspect)
    bool autoSingleChannel = false;  // 未指定 --channel 时自动取最小本地通道(lab)
    std::uint32_t deviceId = 7001;
    std::string deviceName = "nvr";
    std::string reportToken;         // 空 = 用 cfg.token
    bool dryRun = false;             // 干跑: 报告/图片上传都走本地记录实现，不发网络
};

class InspectionAssembly {
public:
    InspectionAssembly();
    ~InspectionAssembly();

    bool build(const AssemblyOptions& opt, std::string& err);
    void logMetrics(const char* tag = "metrics") const;   // 汇总输出当前 Unit/队列指标

    // 配置
    AppConfig cfg;
    // 设备
    std::unique_ptr<NvrDevice>             nvrOwned;
    NvrDevice*                             cam = nullptr;
    std::unique_ptr<CurlCliNvrHttpClient>  nvrHttp;
    std::unique_ptr<IImageUploader>        uploader;   // 始终创建：任务级 upload_url 可用；干跑为记录实现
    DeviceManager                          devices;
    DeviceControlService                   control;
    // 运行时/编排
    RuntimeManager      rt;
    ResourceProfileSet  ps;
    MessageBus          bus;
    UploadWorker        uploadWorker;  // 图片上传服务（声明在 reportUnit 之前，析构晚于 reportUnit）
    ReportUnit          reportUnit;    // 报告处理单元（只依赖 core 接口，由入口/装配根注入总线与上传服务）
    InspectionOrchestrator orch;
    // 推理
#ifdef IOTBOX_ASSEMBLY_WITH_RKNN
    std::unique_ptr<RknnInspector> rknn;    // wantRknn 时
#endif
    MockInspector                  mock;    // wantMock 时
    IInspector*                    inspector = nullptr;
    // 采图/推理单元
    std::vector<std::unique_ptr<YyCaptureUnit>> caps;
    std::unique_ptr<YyInferUnit>                inf;
    // 时序与图像
    HikConfig hik;
#ifdef IOTBOX_ASSEMBLY_WITH_ECC
    std::unique_ptr<EccOffsetEstimator> ecc;
#endif
    IOffsetEstimator*                   offset = nullptr;
#ifdef IOTBOX_ASSEMBLY_WITH_ECC   // 有 OpenCV 构建(iotbox_vision)才具备清晰度/配图能力
    ClarityEstimator                    clarity;
    ReportImageEncoder                  reportImage;   // 入口按需挂给 orch
#endif
    // 观测（只做汇总输出，不参与调度/扩缩容）
    MetricsCollector metrics;
    mutable HardwareSampler hardwareSampler;   // 进程内 CPU/NPU 只读采样；logMetrics 时计算窗口均值
    int         channel = 0;      // 单通道模式用的本地通道; 全通道模式为默认 NVR 通道
    std::size_t usedPoints = 0;   // 本通道接进编排的标定点数(单通道模式有意义)
};

}  // namespace apps
}  // namespace iotbox

#endif  // IOTBOX_APPS_INSPECTION_ASSEMBLY_H
