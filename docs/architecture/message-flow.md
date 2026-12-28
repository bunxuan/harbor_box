# 消息流（Message Flow）

> 对应检查链路的现行实现；类与字段定义见 `include/iotbox/business/inspection_flow.h`、`include/iotbox/business/report_unit.h`、`include/iotbox/core/topics.h`。
> 内部单元之间已改为强类型队列（携带 `FrameLease`），只有“外部命令进入编排者”和“平台报告离开 ReportUnit”经过 `MessageBus`。

## 1. 总览

```
平台 JSON
  │  (MQTT / 注入)
  ▼
MqttEndpoint ──retain/topic 过滤──► YongYaoCodec ──连接/主题鉴权──► MessageBus
                              │  cmd/inspection · cmd/snapshot · cmd/inspection-stop
                              ▼  (lambda: orch.submit(m))
                    InspectionOrchestrator (TypedUnitBase<OrchMessage>)
                      │ 只做调度 / 状态 / 判定 / 收口
                      │ parseInspectionBatch / parseSnapshotBatch
                      │ beginBatch / beginSnapshotBatch → buildRoute / 全拍路线
                      ▼  RunRequest
                    YyCaptureUnit (TypedUnitBase<RunRequest>)
                      │ 转台 → 抓图 → 清晰度重试 → ECC
                      ▼  CapturedEvent{FrameLease}
                    InspectionOrchestrator::onCaptured
                      ├─ snapshotOnly → 锁内构造 ReportRequest → unlock → ReportUnit::submit
                      └─ 普通点 → InferRequest{FrameLease} → YyInferUnit → RecognizedEvent{FrameLease}
                                                                   │ 锁内判定 + 阈值分流 + 构造值快照
                                                                   └─ unlock → ReportUnit::submit
                                                                                  ▼
                                     ReportUnit (TypedUnitBase<ReportRequest>)
                                       │ encodeBatch 一帧只解码一次 / plain 共享 / box clone
                                       │ 原图 JPEG 拷贝一次(shared_ptr) → 立即 frame.reset()
                                       ├─ kEvtInspectionReport (MessageBus) → 装配根 enqueueEgress → POST alarm_upload
                                       └─ ImageUploadRequest → UploadWorker → IImageUploader
                                                                    ├─ snapshot/inspection JPEG → inspection/upload
                                                                    └─ silent JPEG + result_text/confidence → silent_upload_url
```

## 2. 外部命令入口

| 主题常量 | 字符串 | 来源 | 载荷（归一后） | 处理 |
|---|---|---|---|---|
| `kCmdInspection` | `cmd/inspection` | `/polling_task_config` | `message_id` + `tasks[]`（`taskName/cameraSipId/cameraChannel/alarmUpload/algos/presets`） | `parseInspectionBatch` → `beginBatch` |
| `kCmdInspectionStop` | `cmd/inspection-stop` | `/polling_task_stop` | 无 | `requestStop()`/停止屏障：取消当前路线，并忽略顺序号不大于屏障的已入队开始命令 |
| `kCmdSnapshot` | `cmd/snapshot` | `/snapshot_task_config` | `message_id` + `tasks[]`（只取首个非空 `taskName` / `uploadUrl`） | `parseSnapshotBatch` → `beginSnapshotBatch` |

其他主题：`kCmdPersonRun`（`cmd/person-run`，person 链）、`kEvtYongyao`（`evt/yongyao`，未知事件透传）。`kEvtInspectionReport`（`evt/inspection-report`）由 `ReportUnit` 发出（替代旧 `onRecognized` / `emitSnapshotPoint` 内联组装），装配根订阅后交给 L1 egress。

## 3. 常规巡检（`cmd/inspection`）

1. **归一**：codec 产出 `tasks[]`；`algo` 映射到标定 type 位掩码（`Snapshot` = `kAlgoSnapshot = 1u<<30`），认不出的 algo 告警忽略。
2. **解析校验**：`parseInspectionBatch` 要求 `tasks` 为数组；逐 task 校验 `cameraChannel` 非空、`algoMask != 0`、`presets` 里 `presetId > 0`；无效项跳过、不丢整批。
3. **展开路线**：`buildRoute` 查 `channelMap_`（不在映射里则跳过整条 task），对每个预置位调 `pointsOfPreset`：
   - 仅当掩码是纯 `kAlgoSnapshot`：只产出一个 `snapshotOnly=true, busId=0` 的点，不查标定；`algo=all` 的掩码虽然也包含 bit30，但会先剥掉截图位，按普通算法集合展开；
   - 否则按标定表里该 `localChannel + presetSn` 且 type 命中掩码的点展开成业务点；`IInspector::supportedTypeMask()` 不含的 type 在展开时过滤并告警，不产生“未检出”假结论。
4. **下发**：`beginBatch` 组装 `RunRequest{epoch, routeId, channel, presets}` 投给 `YyCaptureUnit`。
5. **采图回流**：`CapturedEvent{routeId, channel, presetSn, ok, attempts, clarity, dx, dy, frame(FrameLease)}` 投回编排者强类型队列；队列拒绝/淘汰时通过 discard hook `frame.reset()` 归还并计入 skipped。
6. **`onCaptured`**：持递归锁查路线与 preset 组；早期失效/缺组直接 `ev.frame.reset()`。分两种：
   - 首点 `snapshotOnly`：锁内按值构造 `ReportRequest`（`meta` 快照、`uploadOriginal=true`、`captureOnly=route.captureOnly`、Snapshot 点、非 captureOnly 才 `toPlatform=true`、`platformSeq` 快照并移动 `FrameLease`）；解锁后提交 `ReportUnit`（无 ReportUnit/提交失败则 `req.frame.reset()`）；短暂回锁 `commitReportOutcomeLocked` 累计并 `markDone`；
   - 其他点：构造 `InferRequest{routeId, channel, presetSn, dx, dy, frame}` 投给 `YyInferUnit`（帧所有权随请求转移）；拒绝则 `ir.frame.reset()` 并整组 skipped 收口。
7. **`onRecognized`**：`RecognizedEvent` 带回 `FrameLease`、`InferenceStatus`、`failedTypeMask` 与 `recs`；从本路线 `presets` 按 `presetSn` 取回 `points`，在递归锁内逐点查标定/判定/双阈值分流，构造值快照 `ReportRequest`（`meta` 值拷贝、`silentText`、`platformSeq=baseJudged+judgedNow`，移动 `FrameLease`）：
   - 整帧失败（`status != Success && failedTypeMask == 0`）跳过该位全部点；部分失败只跳过 `failedTypeMask` 覆盖的标定类型；全部跳过/无点直接 `ev.frame.reset()`，不计报告；
   - 解锁后 `reportUnit_->submit(std::move(req))`（无 reportUnit 或提交失败时请求帧在 submit 内释放）；短暂回锁 `commitReportOutcomeLocked`：提交成功累计 `judged/processedCount/reportCount`，提交失败把判定点回滚为 `skipped` 并告警，最后 `markDone`；
   - 编码、原图拷贝、网络与上传入队都不在 Orchestrator 锁内发生；队列拒绝/淘汰事件时单元或 discard hook 归还 `FrameLease` 并调 `onCapturedDropped`/`onRecognizedDropped`/`onRouteDropped` 计入 skipped 收口。

## 4. 判定结果双阈值分流

配置键：`confidence_low_threshold`（默认 0.1）、`confidence_high_threshold`（默认 0.6），装配时经 `setConfidenceThresholds()` 注入。

| `YyJudgeResult` | 永耀报告（`alarm_upload`） | 我们的检测服务（`silent_upload_url`） |
|---|---|---|
| `!detected`（未检出/未匹配） | 发（不参与阈值） | 不发 |
| `detected && confidence >= high` | 发 | 发 |
| `detected && low <= confidence < high` | 不发 | 发 |
| `detected && confidence < low` | 不发 | 不发 |

- 永耀报告由 `ReportUnit` 逐点 `assembleYyReport` 后发布到 `kEvtInspectionReport`，带 `egressUrl = meta.alarmUpload` 与 `egressToken = meta.token`。同一帧的所有业务点共享一次 `encodeBatch`：无框点/截图点共享 plain base64，命中点各自 clone 画布画框后的 base64；编码失败/无编码器时回落 `PHOTO_BASE64_SLICE` 并累计 `encodeFailed`。
- silent 上传字段：`image`、`channel`、`preset_sn`、`capture_time`、`result_text`（`alarmDesc → alarmValue → alarmType`）、`confidence`。同一帧需要原图上传（snapshot/inspection + 多个 silent 点）时只拷贝一次 JPEG 为 `shared_ptr`，各上传请求共享该 buffer。
- 指标分离：`InspectionOrchestrator::reportCount()` = 已交接给 `ReportUnit` 的平台报告点数（`DONE` 语义，不代表网络送达）；`ReportUnit::reportsGenerated()` = 已组装并发布到总线的报告数；真正 HTTP 成功/失败由 UploadWorker 的 `successCount/failureCount` 与 L1 egress 日志表达。

## 5. 图片采集（`cmd/snapshot`）

- `beginSnapshotBatch` 遍历 `channelMap_` 全部通道，从标定表收集 distinct `presetSn` 生成 `ChannelRoute`：每个预置位一个 `snapshotOnly` 点，`captureOnly=true`，`imageUpload = 报文 uploadUrl ?: snapshot_upload_url`。
- 与巡检共用 `RunRequest → CapturedEvent → onCaptured → ReportRequest → ReportUnit → UploadWorker` 同一条路径；`captureOnly=true` 时 `ReportUnit` 只上传原图（`inspection/upload`），不发平台报告，`onCaptured` 仍按 `judgedNow` 计 `processedCount` 收口（`reportCount` 不增）。
- 普通巡检任务中的 `algo=snapshot` 路线（非 `captureOnly`）也走同一 `ReportUnit` 路径：`encodeBatch` 只编一次 plain 图，发布 `alarm_type="Snapshot"` 平台报告，并上传原图一次。
- 回放入口 `iotbox_replay` 生成的新协议任务带 `algos`：默认每物理预置位生成单预置位任务（该位第一个可用业务点类型），`IOTBOX_REPLAY_ALL=1` 每通道一条任务（所选预置位全部类型并集）。
- 忙（编排者非 `IDLE/DONE`）时新命令直接丢弃并告警。

## 6. 报告出口（L1 egress）

装配根把 `kEvtInspectionReport` 订阅到 `PresentationLayer::enqueueEgress()`；egress 邮箱按条数（1024）与总字节（16MiB）双封顶，满则淘汰最旧并累计 `egressDropped`，单条超预算直接拒收。egress 线程对 `Message.egressUrl` 发 HTTP POST（带 `egressToken`），网络 I/O 不阻塞巡检状态机。`egressUrl` 为空时 `report()` 明确返回失败并告警，不做 MQTT 回落（MQTT 只收不发）；`stopInbound()` 可只停 MQTT 而保留 egress 排空最终报告。

图片上传（snapshot/inspection、silent）走独立的 `UploadWorker`（默认 64 条/16MiB 双上限，单线程调用 `IImageUploader`），不再由 `InspectionOrchestrator` 持有上传队列或线程，也不经 egress 邮箱。`ReportUnit` 只在自己的有界请求队列（复用 `orchestrator` 档位，单线程 REJECT）里排队；每帧在完成 `encodeBatch` 与一次 JPEG 拷贝后立即归还 `FrameLease`，后续 egress 发布与 UploadWorker 排队不再占用帧槽。

### 6.1 停机与完成语义

- 正常结束时 `DONE` 只表示判定完成且报告请求已被 `ReportUnit` 接收；一次性入口（`iotbox_inspect` / `iotbox_lab` / `iotbox_replay`）随后等待 `reportUnit.waitIdle(5000)` 与 `uploadWorker.waitIdle(5000)`，再进入关闭流程。
- 关闭顺序：`layer.stopInbound()` → `orch.requestStop()` → 采图/推理 `stop()` → `orch.stop()` → `reportUnit.stop()`（等待当前请求处理完、取消并归还队列残留帧）→ `uploadWorker.stop()`（取消未发上传、join 在途 HTTP）→ `layer.stop()` 排空 egress → 停设备。两条出口都晚于生产者停止，避免最终报告/图片在停机路上被截断。