# 现行架构（Current Architecture）

> 对应仓库 2026-12 的 `main`（检查链路强类型化 + Snapshot 简化之后）。
> 以 `include/iotbox/` 头文件与 `src/` 实现为准；本文只写不易随实现变动的边界与契约。

## 1. 分层

| 层 | 目录 | 职责 | 关键类型 |
|---|---|---|---|
| L1 表示层 | `include/iotbox/presentation/`、`src/presentation/` | MQTT 入站、连接/主题鉴权、`YongYaoCodec` 归一、`MessageBus`、egress 邮箱（条数+16MiB 双预算）与 HTTP 出口 | `PresentationLayer`、`MqttEndpoint`、`YongYaoCodec`、`AuthService`、`MessageBus`、`CurlCliImageUploader`、`RecordingImageUploader` |
| L2 业务层 | `include/iotbox/business/`、`src/business/` | 巡检/person 编排、采图/推理单元、判定、报告组装 | `InspectionOrchestrator`、`YyCaptureUnit`、`YyInferUnit`、`InspectionJudge`、`PersonOrchestrator` |
| L3 设备与数据 | `include/iotbox/driver/`、`src/driver/` | 设备抽象、NVR/云台/传感器、帧池、HAL | `IDevice`、`IFrameSource`、`NvrDevice`、`PtzDevice`、`FrameBlockPool`、`RockchipHal` |
| 并发底座 | `include/iotbox/core/`、`src/core/` | JSON、日志、队列、单元基座、运行时画像、对外投递契约 | `BoundedQueue`、`WorkerUnitBase`、`TypedUnitBase<Msg>`、`RuntimeManager`、`IMessageBus`（`core/messaging.h`）、`IImageUploader`/`IHttpClient`/`IReportEgress`（`core/egress.h`） |
| 配置/视觉/模型 | `include/iotbox/config/`、`vision/`、`business/inspection/`、`business/person/` | 统一配置装载、图像编解码/清晰度/ECC/标注、RKNN 模型封装 | `AppConfig`、`ImageCodec`、`RknnInspector`、`PersonInspector` |

分层边界：

- 外部协议只在 L1 归一成 `Message`（`payload.topic` + `payload.json`），经 `MessageBus` 进入 L2。
- L2 与 L3 之间只通过 `IDevice` / `IFrameSource` 与服务接口交互；帧统一用 `FrameHandle` + `FrameBlockPool`。
- 外部报告仍走 `MessageBus`（`evt/inspection-report`），由装配根接给 L1 egress 做 HTTP POST；MQTT 只收不发。
- **依赖方向**：`business/` 不 include `presentation/`。业务需要的"投递能力"全部是 core 里的接口——`IMessageBus`（`core/messaging.h`）、`IImageUploader` / `IHttpClient` / `IReportEgress`（`core/egress.h`）；`presentation/` 反向实现它们（`MessageBus`、`CurlCliImageUploader`、`CurlCliHttpClient`、`PresentationLayer`）。只有装配根（`src/apps/inspection_assembly.h`）同时认识两边。

## 2. 并发模型

- 单元 = 一条有界输入队列 + 装配期定死的常驻线程 + 一个 `handleNow`；运行期不增删线程、不改拓扑。
- 队列统一为 `BoundedQueue`（mutex + `std::deque`，可 MPMC），容量按元素条数封顶，满时按 `DropPolicy` 处理：`DISCARD_OLDEST` / `DISCARD_NEWEST` / `REJECT`。`tryPush` 返回 false 表示未入队、资源仍归调用方；只有 `DISCARD_OLDEST` 淘汰旧元素才在锁外调用 discard hook。
- 巡检链默认画像：`orchestrator` / `stream`（采图）/ `detect`（推理）均为 `REJECT`，容量分别按消息在途量配置；实时状态类队列保留 `DISCARD_OLDEST`。
- 基座有两种：
  - `WorkerUnitBase`：队列元素是通用 `Task`/`Message`，用于面向总线的单元（如 `PersonOrchestrator`、`DeviceControlService`）。
  - `TypedUnitBase<Msg>`：队列元素是强类型结构体，用于巡检内部链（`InspectionOrchestrator`、`YyCaptureUnit`、`YyInferUnit`），不经过 JSON 和话题字符串。
- 队列与线程参数来自 `ResourceProfileSet`（`DefaultProfileProvider` 按平台分档），`RuntimeManager::createQueue<T>()` 是装配期唯一建队列入口。

## 3. 巡检与图片采集两条业务线

### 3.1 常规巡检（`cmd/inspection`）

1. `YongYaoCodec` 把平台 `/polling_task_config` 归一为 `tasks[]` JSON，发布到 `cmd/inspection`。
2. `InspectionOrchestrator::submit()` 把总线消息包成 `CommandMsg` 投入强类型队列。
3. `parseInspectionBatch()` 把 JSON 校验成 `InspectionBatch`（`taskName` / `cameraSipId` / `cameraChannel` / `alarmUpload` / `algoMask` / `presets`）；字段校验在这里收口。
4. `beginBatch()` 调 `buildRoute()`：通道必须在 `channelMap_`（`camera.json`）里；按标定表把「预置位 + algo 掩码」展开成 `ChannelRoute.presets[].points[]`。
5. 每条路线组装 `RunRequest` 投给对应本地通道的 `YyCaptureUnit`；采图单元逐预置位转台/抓图/清晰度重试/ECC。
6. 采图结果 `CapturedEvent` 回流编排者：
   - `snapshotOnly` 点：不推理，直接传图（`inspection/upload`），巡检线还会发 `alarm_type="Snapshot"` 的永耀报告；
   - 普通业务点：投 `InferRequest` 给 `YyInferUnit`。
7. 推理结果 `RecognizedEvent` 回流（带 `InferenceStatus` / `failedTypeMask`），按标定 ROI 判定并做双阈值分流（见 `message-flow.md`），发永耀报告或上传 silent 检测服务。推理失败（解码/模型缺失/执行失败/部分失败）按失败类型计入 skipped，绝不当成“未检出/读数 0”上报；route 展开前还会用 `IInspector::supportedTypeMask()` 过滤当前实现不具备的标定类型。
8. 图片上传异步化：`uploadSnapshotFrame` / `uploadSilentResult` 只做 JPEG 自有拷贝并入有界队列（64 条 / 16MiB），由编排者上传 worker 调用 `IImageUploader`；停机时取消未发队列项并 join 在途调用。
8. 一条路线 `judged + skipped == pointTotal` 时收口，全部路线收口后整单 `DONE`。

### 3.2 图片采集（`cmd/snapshot`）

- `parseSnapshotBatch()` 只取 `batchId`、首个非空 `taskName`、`uploadUrl`；报文的 `camera_channel` / `preset_list` 不参与执行。
- `beginSnapshotBatch()` 固定生成「`channelMap_` 全部摄像头 × 该通道标定表里 distinct `presetSn`」的截图路线，`captureOnly=true`：只上传图片（`inspection/upload`），不发判定报告；无标定预置位的通道告警跳过。
- 与巡检互斥：编排者非空闲时直接丢弃新命令，不打断当前路线。

> 注意：`snapshotOnly` 只表示“这个点不推理”；区分是否发报告看路线级 `ChannelRoute.captureOnly`。

## 4. 人员业务（独立链）

`PersonOrchestrator` 仍是 `WorkerUnitBase`，走自己的 NVR HTTP 抓图 + 双模型（`PersonInspector`）链路，不经过 `InspectionOrchestrator`；入口 `iotbox_person_main` / `iotbox_person_probe`。

## 5. 入口与构建目标

- 共享装配：`src/apps/inspection_assembly.{h,cpp}`（config / NVR / Runtime / Orchestrator / Inspector / 采图与推理单元）。图片上传器始终创建（默认 `CurlCliImageUploader`，`dryRun` 为 `RecordingImageUploader`）；干跑报告走 `RecordingHttpClient`；inspector 的能力位传给 orchestrator。
- `iotbox_inspect` 一次性模式不装载 MQTT 配置（只有 `--mqtt` 才连接 broker）；`--task` 接受原始事件或已归一 cmd JSON，并识别归一 snapshot（含 `uploadUrl`、无 `presets/alarmUpload`）；等待按预置位预算 + 无进展看门狗，退出码看终态/processed/skipped/aborted，不再看 reportCount。关闭顺序：停入站 → 取消任务并停采图/推理 → 停编排者/上传 worker → 排空 egress → 停设备。
- `iotbox_replay` 生成的新协议任务带 `algos`：默认每物理预置位一条单预置位任务（只带该位第一个可用业务点类型），`IOTBOX_REPLAY_ALL=1` 每通道一条任务（全部点类型并集）。
- 可执行目标：`iotbox_inspect`（生产常驻/一次性）、`iotbox_lab`（单通道实验）、`iotbox_shots`（预置位抓图）、`iotbox_config_dump`、`iotbox_replay`、`iotbox_offset_probe`、`iotbox_person_main`、`iotbox_person_probe`、`yongyao_test`。
- 构建/运行命令见 [运行手册.md](../运行手册.md)，配置键见 [app_config.md](../app_config.md)。

## 6. 与历史设计的差异（摘要）

- 已删除：`Lane`、`ILink`/`DirectLink`/`QueueLink`/`makeLink`、`SpscRing`、运行期 `resizeThreads`、监控线程、通用巡检链（`submitTask`/`runInspection`/`onDetection`/`evt/detect`/`PresetManager`/`PolicyEngine` 等）。
- L1 已收敛为真实使用的 MQTT 入站 + HTTP 出站：删除空实现的 TCP/HTTP/WebSocket 端点与 `EndpointManager`、`CodecRegistry`/`JsonLineCodec`/`IProtocolCodec` 抽象、`SessionManager`/JWT/DeviceToken 通用鉴权；`PresentationLayer` 直接持有 `MqttEndpoint` 和 `YongYaoCodec`，鉴权仅保留连接白名单 + 主题前缀信任，`MessageBus` 改为普通 mutex + 出锁调用，报告在 `egressUrl` 为空时明确失败，不再回落到空 `MqttEndpoint::send()`。
- `DeviceStatusCache` 现仅在各设备 `open()/close()`（及未被启动的 `heartbeat()`）里写入；`DeviceControlService::readSensor()` 无调用者，当前业务没有消费方。
- 旧的“多文件类交互/下钻设计”已移到 [docs/design-history/](../design-history/)，仅供追溯。