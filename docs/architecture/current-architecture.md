# 现行架构（Current Architecture）

> 对应仓库 2026-12 的 `main`（检查链路强类型化 + Snapshot 简化之后）。
> 以 `include/iotbox/` 头文件与 `src/` 实现为准；本文只写不易随实现变动的边界与契约。

## 1. 分层

| 层 | 目录 | 职责 | 关键类型 |
|---|---|---|---|
| L1 表示层 | `include/iotbox/presentation/`、`src/presentation/` | MQTT 入站、连接/主题鉴权、`YongYaoCodec` 归一、`MessageBus`、egress 邮箱（条数+16MiB 双预算）与 HTTP 出口 | `PresentationLayer`、`MqttEndpoint`、`YongYaoCodec`、`AuthService`、`MessageBus`、`CurlCliImageUploader`、`RecordingImageUploader` |
| L2 业务层 | `include/iotbox/business/`、`src/business/` | 巡检/person 编排、采图/推理单元、判定、报告处理与图片上传 | `InspectionOrchestrator`、`YyCaptureUnit`、`YyInferUnit`、`ReportUnit`、`UploadWorker`、`InspectionJudge`、`PersonOrchestrator` |
| L3 设备与数据 | `include/iotbox/driver/`、`src/driver/` | 设备抽象、NVR/云台/传感器、帧池与 RAII 帧租约、HAL | `IDevice`、`IFrameSource`、`NvrDevice`、`PtzDevice`、`FrameBlockPool`、`FrameLease`、`RockchipHal` |
| 并发底座 | `include/iotbox/core/`、`src/core/` | JSON、日志、队列、单元基座、运行时画像、对外投递契约、轻量只读观测（含进程内 CPU/NPU） | `BoundedQueue`、`WorkerUnitBase`、`TypedUnitBase<Msg>`、`RuntimeManager`、`QueueMetrics`/`UnitMetrics`/`StageMetrics`/`MetricsCollector`、`HardwareSampler`/`HardwareMetrics`、`IMessageBus`（`core/messaging.h`）、`IImageUploader`/`IHttpClient`/`IReportEgress`（`core/egress.h`） |
| 配置/视觉/模型 | `include/iotbox/config/`、`vision/`、`business/inspection/`、`business/person/` | 统一配置装载、图像编解码/清晰度/ECC/标注、RKNN 模型封装 | `AppConfig`、`ImageCodec`、`RknnInspector`、`PersonInspector` |

分层边界：

- 外部协议只在 L1 归一成 `Message`（`payload.topic` + `payload.json`），经 `MessageBus` 进入 L2。
- L2 与 L3 之间只通过 `IDevice` / `IFrameSource` 与服务接口交互；帧统一用 `FrameHandle` + `FrameBlockPool`，跨单元流转用 move-only 的 `FrameLease` 表达单所有权。
- 巡检链的三个职责边界：
  - `InspectionOrchestrator`：只负责调度、路线/任务状态、业务判定与收口（`DONE` 判定 + 报告请求是否已被 `ReportUnit` 接收）；不编码、不拷贝图片、不持有上传队列或上传线程。
  - `ReportUnit`：一次处理「一帧 + 该帧下全部业务点」的值快照 `ReportRequest`；每帧只解码一次（`IReportImageEncoder::encodeBatch`），生成的平台报告 JSON 经 `MessageBus`（`evt/inspection-report`）交装配根给 L1 egress；抓图/silent 原图经 `UploadWorker` 上传。
  - `UploadWorker`：独立的有界图片上传队列（默认 64 条 / 16MiB）+ 单后台线程，只依赖 core 的 `IImageUploader`，不接触帧池。
- 外部报告走 `MessageBus`（`evt/inspection-report`），由装配根接给 L1 egress 做 HTTP POST；MQTT 只收不发。图片上传（snapshot/inspection、silent）走 `UploadWorker → IImageUploader`，不占 egress 邮箱。
- **依赖方向**：`business/` 不 include `presentation/`。业务需要的"投递能力"全部是 core 里的接口——`IMessageBus`（`core/messaging.h`）、`IImageUploader` / `IHttpClient` / `IReportEgress`（`core/egress.h`）；`presentation/` 反向实现它们（`MessageBus`、`CurlCliImageUploader`、`CurlCliHttpClient`、`PresentationLayer`）。只有装配根（`src/apps/inspection_assembly.h`）同时认识两边。

## 2. 并发模型

- 单元 = 一条有界输入队列 + 装配期定死的常驻线程 + 一个 `handleNow`；运行期不增删线程、不改拓扑。
- 队列统一为 `BoundedQueue`（mutex + `std::deque`，可 MPMC），容量按元素条数封顶，满时按 `DropPolicy` 处理：`DISCARD_OLDEST` / `DISCARD_NEWEST` / `REJECT`。`tryPush` 返回 false 表示未入队、资源仍归调用方；只有 `DISCARD_OLDEST` 淘汰旧元素才在锁外调用 discard hook。
- 巡检链默认画像：`orchestrator` / `stream`（采图）/ `detect`（推理）均为 `REJECT`，容量分别按消息在途量配置；实时状态类队列保留 `DISCARD_OLDEST`。
- 基座有两种：
  - `WorkerUnitBase`：队列元素是通用 `Task`/`Message`，用于面向总线的单元（如 `PersonOrchestrator`、`DeviceControlService`）。
  - `TypedUnitBase<Msg>`：队列元素是强类型结构体，用于巡检内部链（`InspectionOrchestrator`、`YyCaptureUnit`、`YyInferUnit`、`ReportUnit`），不经过 JSON 和话题字符串；`post(Msg&&)` 支持 move-only 消息（如携带 `FrameLease` 的 `ReportRequest`）。
- worker 生命周期收口：`start()/stop()` 在基座内用生命周期锁串行化并幂等，线程创建异常会回收已起线程；析构先 `stop()`（`TypedUnitBase`/`WorkerUnitBase` 基类析构兜底，派生类如 `ReportUnit`/`UploadWorker`/`PersonOrchestrator` 也显式先停线程，避免基类析构阶段访问已销毁成员）。`ReportUnit`/`UploadWorker` 的 stop 语义：等待当前处理/在途上传结束，取消未发队列项并释放其帧/字节，之后拒绝新请求；上传 worker 的 stop 是终态。
- 队列与线程参数来自 `ResourceProfileSet`（`DefaultProfileProvider` 按平台分档），`RuntimeManager::createQueue<T>()` 是装配期唯一建队列入口。
- 轻量只读观测（第一步）：`include/iotbox/core/metrics.h` 定义 `QueueMetrics` / `UnitMetrics` / `IMetricsSource` / `MetricsCollector`，只做汇总输出，不参与调度、不增减线程。`BoundedQueue` 记录当前/峰值条数、accepted/rejected/evicted/dequeued 与排队等待（入队打时间戳、出队计算微秒级 wait）；`TypedUnitBase` / `WorkerUnitBase` 在 `runLoop` 统一记录 `handleNow` 执行次数与耗时（微秒级累计/最大，不含 `waitPop` 排队），`UploadWorker` 额外记录条数/字节上限、拒绝/取消、队列等待与上传调用耗时。`RuntimeManager` 仍只保存画像和建队列。
- 第二步内部阶段细分：同一 `metrics.h` 增加 `StageMetrics{name,count,totalUs,maxUs}`、固定槽位无锁累加器 `StageStats` 与 RAII `StageTimer`；`UnitMetrics::stages` 随 `metrics()` 快照输出，`MetricsCollector::format()` 在对应 Unit 下追加 `Stages:` 行（avg/max/n，n 为该阶段进入次数，重试/多次模型调用会累计）。各模块只在自身边界打点，不依赖外部监控线程：
  - `[capture-chN]`：`preset`（单次 `capturePreset` 总耗时）/`ptz`（gotoPreset 控制）/`dwell`（驻留等待）/`snapshot`（每次抓图尝试）/`clarity`（每次清晰度估计）/`ecc`（成功帧偏移估计）；`handleNow` 仍是整条路线的总耗时。
  - `[infer]`：`RknnInspector` 在 `recognize` 内部记录 `decode`（JPEG/BGR 解码）/`preprocess`（灰度、缩放、指针 ROI 拉正）/`meter`/`pointer`/`box`/`glass`（各模型原始 run）/`postprocess`（检测/分割解码与指针角度），经 `IInspector::fillStageMetrics()` 并入 `YyInferUnit::metrics()`；`MockInspector` 默认无细分。
  - `[report]`：`encode`（`encodeBatch`）/`copy-jpeg`（原图拷贝一次）/`report`（逐点平台报告组装+发布）/`upload`（向 `UploadWorker` 入队）。
  - `[orchestrator]`：`judge`（逐业务点 `InspectionJudge::judge`）/`submit`（向 `ReportUnit` 交接请求）。
  - `[upload]`：队列等待与 `UploadWorker` 的 Process（上传器调用耗时）已由第一步的 Wait/Process 行给出，不重复建 Stage 行。
- 第三步进程内硬件指标：`include/iotbox/core/hardware_metrics.h` / `src/core/hardware_metrics.cpp` 提供只读 `HardwareSampler`，不参与调度、不增线程、不是独立监控服务。构造时取 CPU 基线，每次 `sample()` 计算相对上次采样的窗口均值：
  - CPU：Linux 读取 `/proc/self/stat` 的 utime+stime 计算进程 CPU 占用（`100% = 1 核`，多核可超过 100%）与累计 CPU 时间，并读取 `/proc/self/task/<tid>/stat` 输出 top N 线程 CPU 占用（线程名取 comm）；Windows 用 `GetProcessTimes` 仅给进程级，线程列表为空。
  - NPU：RK3588 负载文件按“显式路径 → `IOTBOX_NPU_LOAD_PATH` → `/sys/kernel/debug/rknpu/load`、`/sys/class/devfreq/fdab0000.npu/load`”尽力读取；支持 `Core0: x%, Core1: y%` 取平均和 `x@频率`/纯数字格式；读不到或格式不认识时输出 `unavailable` 及尝试路径，不阻断业务、不假设板端一定存在该接口。
  - 输出：`MetricsCollector::format()` 之后追加 `HARBOR HARDWARE METRICS` 区块（`[Hardware]`：CPU Usage / CPU Threads / NPU Usage）；`InspectionAssembly::logMetrics()` 同时采样并输出（随 `inspect_main` 周期/收尾、`lab_main` 收尾日志），`iotbox_person_main` 退出时也输出一次硬件块。

## 3. 巡检与图片采集两条业务线

### 3.1 常规巡检（`cmd/inspection`）

1. `YongYaoCodec` 把平台 `/polling_task_config` 归一为 `tasks[]` JSON，发布到 `cmd/inspection`。
2. `InspectionOrchestrator::submit()` 把总线消息包成 `CommandMsg` 投入强类型队列。
3. `parseInspectionBatch()` 把 JSON 校验成 `InspectionBatch`（`taskName` / `cameraSipId` / `cameraChannel` / `alarmUpload` / `algoMask` / `presets`）；字段校验在这里收口。
4. `beginBatch()` 调 `buildRoute()`：通道必须在 `channelMap_`（`camera.json`）里；按标定表把「预置位 + algo 掩码」展开成 `ChannelRoute.presets[].points[]`。
5. 每条路线组装 `RunRequest` 投给对应本地通道的 `YyCaptureUnit`；采图单元逐预置位转台/抓图/清晰度重试/ECC。
6. 采图结果 `CapturedEvent`（携带 `FrameLease`）回流编排者：
   - `snapshotOnly` 点：不推理，编排者在锁内按值构造 `ReportRequest`（`uploadOriginal=true`、`captureOnly` 取路线值、`toPlatform=!captureOnly`），解锁后提交 `ReportUnit`；由 `ReportUnit` 统一做原图上传（captureOnly/巡检截图）和 `alarm_type="Snapshot"` 平台报告；
   - 普通业务点：把帧所有权随 `InferRequest` 投给 `YyInferUnit`；推理队列拒绝则立即归还帧并整组计 skipped。
7. 推理结果 `RecognizedEvent` 回流（带 `InferenceStatus` / `failedTypeMask` 与 `FrameLease`）：编排者在锁内只完成查路线/标定、逐点判定与双阈值分流、构造值快照 `ReportRequest`（`meta` 值拷贝、点表、`platformSeq` 快照、`silentText`）；解锁后提交 `ReportUnit`，再短暂回锁按提交结果累计 `judged/skipped/processed/reportCount` 并 `markDone`。锁内不做图像编码、网络调用或队列入队。推理失败（解码/模型缺失/执行失败/部分失败）按失败类型计入 skipped，绝不当成“未检出/读数 0”上报；route 展开前还会用 `IInspector::supportedTypeMask()` 过滤当前实现不具备的标定类型。
8. `ReportUnit` 一次处理一帧的全部业务点：只调用一次 `IReportImageEncoder::encodeBatch`（一帧只解码一次；无框点共享 plain base64，命中点各自 clone 画布画框）；需要原图上传时把 JPEG 复制一份为 `shared_ptr<const vector<uint8_t>>`（多个 silent 点共享），随后立即 `frame.reset()` 归还帧槽；逐点发布 `kEvtInspectionReport` 并把 snapshot/silent 上传交给 `UploadWorker`。无编码能力/编码失败时报告回落占位串并计 `encodeFailed`。
9. 一条路线 `judged + skipped == pointTotal` 时收口，全部路线收口后整单 `DONE`。`DONE` 只表示判定完成且最终报告请求已被 `ReportUnit` 接收（`reportCount` 统计已交接给 `ReportUnit` 的平台报告点数），不代表网络已送达；一次性入口在 `DONE` 后额外等待 `ReportUnit` 与 `UploadWorker` idle。

### 3.2 图片采集（`cmd/snapshot`）

- `parseSnapshotBatch()` 只取 `batchId`、首个非空 `taskName`、`uploadUrl`；报文的 `camera_channel` / `preset_list` 不参与执行。
- `beginSnapshotBatch()` 固定生成「`channelMap_` 全部摄像头 × 该通道标定表里 distinct `presetSn`」的截图路线，`captureOnly=true`：经与巡检相同的 `CapturedEvent → ReportRequest → ReportUnit → UploadWorker` 路径只上传图片（`inspection/upload`），不发判定报告；无标定预置位的通道告警跳过。
- `cmd/snapshot` 与巡检互斥：编排者非空闲时直接丢弃新命令，不打断当前路线。Snapshot 点即使来自普通巡检任务（`algo=snapshot` 的非 captureOnly 路线），也由 `ReportUnit` 走同一条路径生成 `Snapshot` 平台报告并上传原图一次。

> 注意：`snapshotOnly` 只表示“这个点不推理”；区分是否发报告看路线级 `ChannelRoute.captureOnly`。

## 4. 人员业务（独立链）

`PersonOrchestrator` 仍是 `WorkerUnitBase`，走自己的 NVR HTTP 抓图 + 双模型（`PersonInspector`）链路，不经过 `InspectionOrchestrator`；入口 `iotbox_person_main` / `iotbox_person_probe`。

## 5. 入口与构建目标

- 共享装配：`src/apps/inspection_assembly.{h,cpp}`（config / NVR / Runtime / Orchestrator / Inspector / 采图与推理单元 / `ReportUnit` / `UploadWorker`）。`ReportUnit` 复用 `orchestrator` 档位（单线程、REJECT），装配根把它接到 `MessageBus`、`UploadWorker`、`InspectionOrchestrator`（`setReportUnit`）；`UploadWorker` 始终注入图片上传器（默认 `CurlCliImageUploader`，`dryRun` 为 `RecordingImageUploader`）；干跑报告走 `RecordingHttpClient`；inspector 的能力位传给 orchestrator。成员声明顺序保证 `reportUnit` 先于 `uploadWorker` 析构。
- `iotbox_inspect` 一次性模式不装载 MQTT 配置（只有 `--mqtt` 才连接 broker）；`--task` 接受原始事件或已归一 cmd JSON，并识别归一 snapshot（含 `uploadUrl`、无 `presets/alarmUpload`）；等待按预置位预算 + 无进展看门狗，退出码看终态/processed/skipped/aborted，不再看 reportCount。装配根在 `metrics` 中注册 orchestrator/report/upload/infer/capture-chN；`inspect_main` 默认每 30s（`IOTBOX_METRICS_INTERVAL_MS` 可调，0 关闭周期）输出一次指标，停机收尾再输出最终快照；`lab_main` 停机后输出最终快照；两者每次输出均拼上 `HardwareSampler` 的 CPU/NPU 区块。`DONE` 后依次等待 `reportUnit.waitIdle(5000)`、`uploadWorker.waitIdle(5000)`；日志分别打印编排者进度、ReportUnit 队列/生成/编码失败/上传交接统计、UploadWorker 队列/成功/失败/丢弃统计。关闭顺序：停入站 → 取消任务并停采图/推理 → 停编排者 → 停 ReportUnit（处理当前项并归还队列残留帧）→ 停 UploadWorker（取消未发上传、join 在途）→ 排空 egress → 停设备。
- `iotbox_lab` 与 `iotbox_replay` 同样装配并启动 `UploadWorker`/`ReportUnit`，`DONE` 后等待两者 idle，关闭顺序与 `iotbox_inspect` 一致；`iotbox_replay` 的 `ReportUnit` 挂真实 `ReportImageEncoder`（一次 `encodeBatch`）并把报告发布到 `MessageBus`。
- `iotbox_replay` 生成的新协议任务带 `algos`：默认每物理预置位一条单预置位任务（只带该位第一个可用业务点类型），`IOTBOX_REPLAY_ALL=1` 每通道一条任务（全部点类型并集）。
- 可执行目标：`iotbox_inspect`（生产常驻/一次性）、`iotbox_lab`（单通道实验）、`iotbox_shots`（预置位抓图）、`iotbox_config_dump`、`iotbox_replay`、`iotbox_offset_probe`、`iotbox_person_main`、`iotbox_person_probe`、`yongyao_test`。
- 构建/运行命令见 [运行手册.md](../运行手册.md)，配置键见 [app_config.md](../app_config.md)。

## 6. 与历史设计的差异（摘要）

- 已删除：`Lane`、`ILink`/`DirectLink`/`QueueLink`/`makeLink`、`SpscRing`、运行期 `resizeThreads`、监控线程、通用巡检链（`submitTask`/`runInspection`/`onDetection`/`evt/detect`/`PresetManager`/`PolicyEngine` 等）。
- L1 已收敛为真实使用的 MQTT 入站 + HTTP 出站：删除空实现的 TCP/HTTP/WebSocket 端点与 `EndpointManager`、`CodecRegistry`/`JsonLineCodec`/`IProtocolCodec` 抽象、`SessionManager`/JWT/DeviceToken 通用鉴权；`PresentationLayer` 直接持有 `MqttEndpoint` 和 `YongYaoCodec`，鉴权仅保留连接白名单 + 主题前缀信任，`MessageBus` 改为普通 mutex + 出锁调用，报告在 `egressUrl` 为空时明确失败，不再回落到空 `MqttEndpoint::send()`。
- `DeviceStatusCache` 现仅在各设备 `open()/close()`（及未被启动的 `heartbeat()`）里写入；`DeviceControlService::readSensor()` 无调用者，当前业务没有消费方。
- 旧的“多文件类交互/下钻设计”已移到 [docs/design-history/](../design-history/)，仅供追溯。