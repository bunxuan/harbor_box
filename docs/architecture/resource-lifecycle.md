# 资源生命周期（Resource Lifecycle）

> 覆盖帧句柄与帧块池、强类型消息里的所有权转移、队列背压丢弃、任务停止/换批的作废规则。
> 实现见 `include/iotbox/driver/driver.h`（`FrameBlockPool`）、`include/iotbox/core/runtime.h`、`src/business/inspection/`。

## 1. FrameBlockPool：槽位与句柄

- 池由固定数量的槽位组成；每槽一段帧缓冲 + 一个打包原子控制字 `ctl = [epoch:高32 | refs:低32]`。
- 句柄 `FrameHandle` 只存 `{index, epoch}`（小值，可跨队列拷贝），不携带缓冲指针。
- 不变量：**「校验 epoch」与「增减 refs」必须是同一个 CAS**——防止在 retain 间隙槽位被回收复用后给新帧误加引用；`release` 同理只在 epoch 匹配时减引用。
- 分配：空闲位图 CAS 占位 → `ctl = [epoch+1 | refs=1]`（生产者拥有第一个引用；epoch+1 让所有旧句柄立即失效）。
- 回收：`release` 减到 0 时清位图位并释放槽位；`recycle()` 等价于 `release()`。
- 访问：`map()` / `getMeta()` / `setMeta()` 都会校验 epoch 且要求 `refs > 0`，不符返回空/失败；`retain()` 同样拒绝 `refs == 0` 的已归零句柄，防止零引用句柄“复活”。该检查只挡陈旧句柄，完整并发所有权仍依赖调用方持有有效引用。

## 2. FrameLease：RAII 单所有权与一帧的典型生命周期

- `FrameLease`（`driver.h`）是 move-only 的帧槽所有权凭据：持有 `FrameBlockPool*` + `FrameHandle`，析构或 `reset()` 自动 `pool->release(handle)`；禁止拷贝，只允许 `std::move` 转移；支持布尔判断、`handle()`、`pool()`。它替代各层手工 `pool.release(handle)`，避免双重释放/漏放。
- `CapturedEvent`、`InferRequest`、`RecognizedEvent`、`ReportRequest` 全部携带 `FrameLease`（`CaptureOutcome.frame` 也是）；帧池只在测试构造 lease 时直接出现，`InspectionOrchestrator` 不再持有 `framePool_`。需要多消费者时必须显式 `retain()` 再包第二个 lease；当前巡检链单拥有者。

以巡检链为例（帧所有权随消息移动，所有早退/拒绝/淘汰路径都由析构或 `reset()` 归还）：

```
NvrDevice::grab() / 采图单元抓图
  │  acquire → refs=1（生产者持有）
  ▼
YyCaptureUnit::PresetCapturer 抓图成功立即包成 FrameLease
  │  清晰度/ECC 重试：不合格帧 lease.reset() 归池后再抓
  │  构造 CapturedEvent{frame=std::move(lease)} → 投编排者队列（移动所有权）
  ▼
InspectionOrchestrator::onCaptured(CapturedEvent&)
  ├─ snapshotOnly：锁内构造 ReportRequest{frame=std::move(ev.frame)} → unlock 提交 ReportUnit
  │                  ▼
  │            ReportUnit::process：encodeBatch(一帧一次解码) → 拷贝原图一次(shared_ptr)
  │                                  → req.frame.reset() 归还帧槽 → 发报告/交上传
  └─ 普通路径：构造 InferRequest{frame=std::move(ev.frame)} → 投 YyInferUnit
                  │ 拒绝/淘汰：lease.reset() 归池
                  ▼
             YyInferUnit 推理 → 构造 RecognizedEvent{frame=std::move(req.frame), recs} → 投回编排者
                  │ 拒绝/淘汰：lease.reset() 归池
                  ▼
             InspectionOrchestrator::onRecognized(RecognizedEvent&)
               锁内判定/构造值快照 ReportRequest{frame=std::move(ev.frame)}
               → unlock 提交 ReportUnit（无 ReportUnit/提交失败由 submit 释放 lease 并回滚 skipped）
```

规则：
- 一个结构体/队列消息持有帧时，**只有一个拥有者**；转移即移动 `FrameLease`，不拷贝、不手工 release。
- 采图失败 `CapturedEvent.ok=false` 时 `frame` 为空 lease，编排者按 skipped 计数，不访问空句柄。
- 模糊帧重拍：`PresetCapturer` 在清晰度不达标/取消/重拍时 `frame.reset()` 自动归池后再抓下一张；抓图流程任何失败返回都会自动归还已包 lease 的帧。
- 投递失败由发送方兜底：`CapturedEvent` / `RecognizedEvent` / `InferRequest` 入队失败（队列满/无接收者）时，发送方直接 `frame.reset()` 归还帧，并调用 `onCapturedDropped` / `onRecognizedDropped` / `onRouteDropped` 让编排者把该预置位计入 skipped 收口。
- `ReportUnit` 帧持有时间刻意压到最短：`encodeBatch` 与一次原图 JPEG 拷贝完成后立即 `req.frame.reset()`；之后平台报告发布（含 base64 JSON）与多点上传递交只使用自有内存与 `shared_ptr<const vector<uint8_t>>`，网络阻塞不影响帧池回收。
- 采图/推理单元按单调 `epoch` 判断旧路线：`handleNow` 直接丢弃 `req.epoch != epoch_.load()`；取消不依赖可被新路线清零的 abort 标志。

## 3. 队列背压与丢弃钩子

- `BoundedQueue`（mutex + `std::deque<Entry>`）按元素条数封顶；每个 Entry 带成功入队时间戳，用于出队时统计排队等待。队列自身维护容量/当前/峰值、accepted/rejected/evicted/dequeued、waitTotalUs/waitMaxUs 并通过 `metrics()` 输出（`watermark()` 保持为当前长度）；`TypedUnitBase` / `WorkerUnitBase` 在 `runLoop` 记录 `handleNow` 次数与微秒级耗时，各模块再用 `StageStats`/`StageTimer` 在自身边界记录内部阶段（采集 ptz/dwell/snapshot/clarity/ecc、推理 decode/preprocess/各模型/postprocess、报告 encode/copy-jpeg/report/upload、编排 judge/submit），统一由装配根的 `MetricsCollector` 汇总。满时按 `DropPolicy`：
  - `DISCARD_OLDEST`：淘汰队列里最旧的元素（先移出、解锁后再调用 discard hook），新元素入队并返回 true；
  - `DISCARD_NEWEST`：`tryPush` 返回 false，新元素未入队、归调用方；
  - `REJECT`：`tryPush` 返回 false，新元素未入队、归调用方（不是阻塞等待）。
- 队列可设 `setDiscardHook(fn)`：只有 `DISCARD_OLDEST` 淘汰旧元素时调用钩子；`tryPush` 返回 false 时队列不对新元素调用钩子，避免与调用方的兜底释放重复回收。
- 巡检链的钩子接线（全部改为 `frame.reset()` 自动归池）：
  - `InspectionOrchestrator::init`：入队淘汰旧消息时，若是 `CapturedEvent` / `RecognizedEvent`，`frame.reset()` 并调 `onCapturedDropped` / `onRecognizedDropped` 计入 skipped；
  - `YyInferUnit::init`：入队淘汰旧请求时 `InferRequest::frame.reset()` 并调 `onRecognizedDropped`；
  - `YyCaptureUnit::init`：入队淘汰旧 `RunRequest` 时调 `onRouteDropped`（剩余点计入 skipped + aborted 并收口）；
  - `ReportUnit::init`：入队淘汰旧 `ReportRequest` 时 `req.frame.reset()`、`pending--`、`requestsDropped++` 并通知 idle。
- 也就是说：**带帧的消息只要可能被队列淘汰，就必须有对应的归还钩子**，否则槽位泄漏直至池耗尽；被 `REJECT` / `DISCARD_NEWEST` 拒绝的帧由发送方在 `post()!=0` / `submit()==false` 分支自行归还并通知编排者收口。
- `ReportUnit` 独立有界请求队列（复用 `orchestrator` 档位：默认单线程、REJECT）：`submit` 失败时显式 `req.frame.reset()` 并返回 false；`stop()` 先停线程（等待当前帧处理完），再排空输入队列、逐条 `reset()` 残留帧并计 `requestsDropped`。`pending_` 计数（队列内 + 处理中）只在 `pending_==0` 时通过 `idleCv_` 唤醒 `waitIdle()`，避免丢唤醒。

## 4. 任务代数 `epoch` 与作废

- 编排者维护单调 `epoch_`；每次 `abortRoutes()`（换批/停止前）自增，并 `setEpoch(epoch_)` 通知各采图单元；不再调用独立的 `requestAbort` 标志，避免竞态。
- `RunRequest.epoch` 随路线下发；采图单元在 route 开始、每个预置位、驻留 50ms 切片与抓图重试边界检查 `epoch` 和 `running_`，取消时不再等待整条路线或完整 dwell。
- 选任务/换 batch 时 `abortRoutes()` 会把未完成的 `pointTotal - judged - skipped` 计入 `abortedCount_`，再清空 `routes_`。
- `cmd/inspection-stop` → `requestStop()`（或 `requestStopUpTo(seq)`）：设置停止屏障（提交顺序号 <= 屏障的未执行开始命令会被忽略），取消当前路线，但不阻塞等待；随后 `stop()` 停线程并排空输入队列。
- 一次性入口关闭顺序：`stopInbound()`（停 MQTT 入站，保留 egress）→ `requestStop()` → 停采图/推理单元（取消并 join，归还排队帧）→ 停编排者（排空收件箱帧）→ `reportUnit.stop()`（处理当前请求、取消并归还队列残留帧）→ `uploadWorker.stop()`（取消未发上传、join 在途 HTTP）→ `layer.stop()` 排空 egress 最终报告 → 停设备。`DONE` 后进入关闭前先等待 `reportUnit.waitIdle(5000)` 与 `uploadWorker.waitIdle(5000)`。
- 生命周期基座：`WorkerUnitBase` / `TypedUnitBase` 的 `start()/stop()` 用锁串行化、幂等并处理线程创建异常；析构先 `stop()`。`ReportUnit` / `UploadWorker` / `PersonOrchestrator` / `DeviceControlService` 在自己的析构体显式先 `stop()`，保证线程在成员析构前退出并 join。`UploadWorker` 把 stop 视为终态（stop 后拒绝重启与新请求），并有条数+字节双上限（默认 64 条 / 16MiB）。

## 5. 编排者状态的收口

- 每条路线一个 `RouteContext{route, judged, skipped, done}`；业务点成功/失败各加一，`snapshotOnly` 路径也计入 `judged`（`captureOnly` 路线 `judged/processedCount++` 但 `reportCount` 不增）。
- `markDone(routeId)` 在该路线 `judged + skipped >= pointTotal` 时置 `done`；所有路线 `done` 后 `running_=false`、`phase_=DONE`。所有路线都缺采图单元时，`dispatchRoute()` 也会把缺失点数计入 `skipped` 后调用 `markDone()` 收口。
- `DONE` 语义：判定完成 + 最终 `ReportRequest` 已被 `ReportUnit` 接收，**不代表网络已送达**。`reportCount_` 统计已交接给 `ReportUnit` 的平台报告点数；提交失败（无 `ReportUnit`/其队列拒绝/已停止）时 `commitReportOutcomeLocked()` 把本次判定点回滚计入 `skipped`、不增加 `processedCount/reportCount`，帧已在 `submit` 内释放并最终 `markDone`。
- 锁边界：`onCaptured` / `onRecognized` 持 `std::unique_lock<std::recursive_mutex>` 只做路线/点表查找、判定、阈值分流与值快照 `ReportRequest` 构造；`ReportUnit::submit` 在解锁后执行，提交后短暂回锁只更新路线/全局计数并 `markDone`。锁内不做图像编码、JPEG 拷贝、网络调用或队列入队；代价是提交窗口内若并发 `requestStop/abortRoutes` 清空路线，回锁 commit 因路线不存在直接返回，但已提交给 `ReportUnit` 的请求仍按值快照正常处理（不读已清空路线）。
- 主线程/入口通过 `progress()` 读一致快照（phase/total/judged/skipped/processed/reports/aborted），单独 getter 也与编排线程写入共用 `mtx_`，不再无锁读普通成员。
- 迟到/未知 `routeId` 的事件（已换批/已停止）在 `onCaptured` / `onRecognized` 入口直接 `frame.reset()` 丢弃，不产生报告。
- 关键约束：`onCaptured` / `onRecognized` / `ReportUnit::process` 的每条早退路径（无路线、缺标定、缺 preset 组、推理失败跳过、提交失败、process 异常）都必须确保 `FrameLease` 被 reset 或析构归还；`ReportUnit` 在拷贝/编码后、发布/上传前就归还帧。
- 推理失败状态（`DecodeFailed`/`ModelUnavailable`/`ExecutionFailed`/`PartialFailure`）由 `RecognizedEvent` 带到 `onRecognized`：失败点计入 skipped，不产出“未检出/读数 0”的平台报告；`handleNow` 识别事件和队列拒绝/淘汰都走同一 skipped 收口。
- 观测指标分工：`ReportUnit` 提供 `requestsQueued/Processed/Dropped/pendingCount/reportsGenerated/encodeFailed/uploadRequestsQueued/Rejected`；`UploadWorker` 提供 `queuedCount/successCount/failureCount/droppedCount/queuedBytes`。`ReportUnit` 队列拒绝的请求计 `requestsDropped` 并由 `submit` 归还帧；`UploadWorker` 队列满/超预算计 `dropped` 拒绝入队（报告已生成但图片未上传，由入口日志区分）。

## 6. 设备状态缓存（现状说明）

- `DeviceStatusCache` 用 `mutex` 保护一份 `DeviceStatus` 拷贝，`publish()/snapshot()` 都取同一把锁（版本号仍按 2 步长递增）。目前在设备 `open()/close()` 时写入一次；`heartbeat()` 仅由 `DeviceManager::startAll()/startHeartbeat()` 启动的线程调用，而当前应用装配未调用这两个入口。
- 唯一读者 `DeviceControlService::readSensor()` 目前无调用者。因此它当前不参与业务链路；保留与否待后续决定。