# 消息流（Message Flow）

> 对应检查链路的现行实现；类与字段定义见 `include/iotbox/business/inspection_flow.h`、`include/iotbox/core/topics.h`。
> 内部单元之间已改为强类型队列，只有“外部命令进入编排者”和“报告离开编排者”经过 `MessageBus`。

## 1. 总览

```
平台 JSON
  │  (MQTT / 注入)
  ▼
MqttEndpoint ──retain/topic 过滤──► YongYaoCodec ──连接/主题鉴权──► MessageBus
                              │  cmd/inspection · cmd/snapshot · cmd/inspection-stop
                              ▼  (lambda: orch.submit(m))
                    InspectionOrchestrator (TypedUnitBase<OrchMessage>)
                      │ parseInspectionBatch / parseSnapshotBatch
                      │ beginBatch / beginSnapshotBatch → buildRoute / 全拍路线
                      ▼  RunRequest
                    YyCaptureUnit (TypedUnitBase<RunRequest>)
                      │ 转台 → 抓图 → 清晰度重试 → ECC
                      ▼  CapturedEvent
                    InspectionOrchestrator::onCaptured
                      ├─ 首点 snapshotOnly → 直接 uploadSnapshotFrame → (巡检线) emitSnapshotPoint
                      └─ 其他 → InferRequest → YyInferUnit → RecognizedEvent → onRecognized
                                                                       │ 判定 + 阈值分流
                                        ┌──────────────────────────────┴──────────────────────────────┐
                                        ▼                                                             ▼
                         kEvtInspectionReport (MessageBus)                              uploadSilentResult (HTTP)
                         → 装配根 enqueueEgress → POST alarm_upload                     → POST silent_upload_url
```

## 2. 外部命令入口

| 主题常量 | 字符串 | 来源 | 载荷（归一后） | 处理 |
|---|---|---|---|---|
| `kCmdInspection` | `cmd/inspection` | `/polling_task_config` | `message_id` + `tasks[]`（`taskName/cameraSipId/cameraChannel/alarmUpload/algos/presets`） | `parseInspectionBatch` → `beginBatch` |
| `kCmdInspectionStop` | `cmd/inspection-stop` | `/polling_task_stop` | 无 | `requestStop()`/停止屏障：取消当前路线，并忽略顺序号不大于屏障的已入队开始命令 |
| `kCmdSnapshot` | `cmd/snapshot` | `/snapshot_task_config` | `message_id` + `tasks[]`（只取首个非空 `taskName` / `uploadUrl`） | `parseSnapshotBatch` → `beginSnapshotBatch` |

其他主题：`kCmdPersonRun`（`cmd/person-run`，person 链）、`kEvtYongyao`（`evt/yongyao`，未知事件透传）。`kEvtInspectionReport`（`evt/inspection-report`）是 `onRecognized` / `emitSnapshotPoint` 发出的报告事件，装配根订阅后交给 L1 egress。

## 3. 常规巡检（`cmd/inspection`）

1. **归一**：codec 产出 `tasks[]`；`algo` 映射到标定 type 位掩码（`Snapshot` = `kAlgoSnapshot = 1u<<30`），认不出的 algo 告警忽略。
2. **解析校验**：`parseInspectionBatch` 要求 `tasks` 为数组；逐 task 校验 `cameraChannel` 非空、`algoMask != 0`、`presets` 里 `presetId > 0`；无效项跳过、不丢整批。
3. **展开路线**：`buildRoute` 查 `channelMap_`（不在映射里则跳过整条 task），对每个预置位调 `pointsOfPreset`：
   - 仅当掩码是纯 `kAlgoSnapshot`：只产出一个 `snapshotOnly=true, busId=0` 的点，不查标定；`algo=all` 的掩码虽然也包含 bit30，但会先剥掉截图位，按普通算法集合展开；
   - 否则按标定表里该 `localChannel + presetSn` 且 type 命中掩码的点展开成业务点；`IInspector::supportedTypeMask()` 不含的 type 在展开时过滤并告警，不产生“未检出”假结论。
4. **下发**：`beginBatch` 组装 `RunRequest{epoch, routeId, channel, presets}` 投给 `YyCaptureUnit`。
5. **采图回流**：`CapturedEvent{routeId, channel, presetSn, ok, attempts, clarity, dx, dy, frame}` 投回编排者强类型队列。
6. **`onCaptured`**：
   - 首点 `snapshotOnly`：整帧JPEG复制到上传请求自有内存并入异步队列 `uploadSnapshotFrame`（表示是否成功入队，不再代表 HTTP 已成功）→ `emitSnapshotPoint(..., queued)`（`captureOnly=true` 时日志按 queued / skipped-rejected 记录，真正 HTTP 成败由上传 worker 日志与计数表达）→ 归还帧 → `markDone`；
   - 其他：构造 `InferRequest{routeId, channel, presetSn, dx, dy, frame}` 投给 `YyInferUnit`（帧所有权随请求转移）。
7. **`onRecognized`**：`RecognizedEvent` 带回帧、`InferenceStatus`、`failedTypeMask` 与 `recs`；从本路线 `presets` 按 `presetSn` 取回 `points`，逐点查标定：
   - 整帧失败（`status != Success && failedTypeMask == 0`）跳过该位全部点；部分失败只跳过 `failedTypeMask` 覆盖的标定类型；计入 `skipped`、不发永耀/silent 请求；
   - 其余点 `judge()`，按双阈值分流后归还帧；队列拒绝/淘汰事件时单元或 discard hook 调 `onCapturedDropped`/`onRecognizedDropped`/`onRouteDropped` 计入 skipped 收口。

## 4. 判定结果双阈值分流

配置键：`confidence_low_threshold`（默认 0.1）、`confidence_high_threshold`（默认 0.6），装配时经 `setConfidenceThresholds()` 注入。

| `YyJudgeResult` | 永耀报告（`alarm_upload`） | 我们的检测服务（`silent_upload_url`） |
|---|---|---|
| `!detected`（未检出/未匹配） | 发（不参与阈值） | 不发 |
| `detected && confidence >= high` | 发 | 发 |
| `detected && low <= confidence < high` | 不发 | 发 |
| `detected && confidence < low` | 不发 | 不发 |

- 永耀报告走 `kEvtInspectionReport`，带 `egressUrl = route.alarmUpload` 与 `egressToken`；`ReportImage` 命中时画框，否则用整帧原图。
- silent 上传字段：`image`、`channel`、`preset_sn`、`capture_time`、`result_text`（`alarmDesc → alarmValue → alarmType`）、`confidence`。

## 5. 图片采集（`cmd/snapshot`）

- `beginSnapshotBatch` 遍历 `channelMap_` 全部通道，从标定表收集 distinct `presetSn` 生成 `ChannelRoute`：每个预置位一个 `snapshotOnly` 点，`captureOnly=true`，`imageUpload = 报文 uploadUrl ?: snapshot_upload_url`。
- 与巡检共用 `RunRequest → CapturedEvent → onCaptured` 同一条采图路径；`onCaptured` 将图片入异步上传队列并 `emitSnapshotPoint`（因 `captureOnly=true` 只 `judged/processedCount++`，不发报告）。
- 回放入口 `iotbox_replay` 生成的新协议任务带 `algos`：默认每物理预置位生成单预置位任务（该位第一个可用业务点类型），`IOTBOX_REPLAY_ALL=1` 每通道一条任务（所选预置位全部类型并集）。
- 忙（编排者非 `IDLE/DONE`）时新命令直接丢弃并告警。

## 6. 报告出口（L1 egress）

装配根把 `kEvtInspectionReport` 订阅到 `PresentationLayer::enqueueEgress()`；egress 邮箱按条数（1024）与总字节（16MiB）双封顶，满则淘汰最旧并累计 `egressDropped`，单条超预算直接拒收。egress 线程对 `Message.egressUrl` 发 HTTP POST（带 `egressToken`），网络 I/O 不阻塞巡检状态机。`egressUrl` 为空时 `report()` 明确返回失败并告警，不做 MQTT 回落（MQTT 只收不发）；`stopInbound()` 可只停 MQTT 而保留 egress 排空最终报告。图片上传（inspection/silent）由编排者的异步有界上传 worker 经 `IImageUploader` 发 HTTP（队列 64 条 / 16MiB），不经 egress 邮箱。