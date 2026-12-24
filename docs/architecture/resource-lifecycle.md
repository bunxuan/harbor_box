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

## 2. 一帧的典型生命周期

以巡检链为例（帧所有权随消息转移，不在多个结构间共享）：

```
NvrDevice::grab() / 采图单元抓图
  │  acquire → refs=1（生产者持有）
  ▼
YyCaptureUnit 处理并重试清晰度/ECC
  │  构造 CapturedEvent{frame} → post 给编排者队列（拷贝句柄，不 retain；所有权转移）
  ▼
InspectionOrchestrator::onCaptured(CapturedEvent&)
  ├─ snapshotOnly 路径：encode/upload → release(frame) → markDone
  └─ 普通路径：构造 InferRequest{frame} → post 给 YyInferUnit（所有权转移）
                  ▼
             YyInferUnit 推理 → 构造 RecognizedEvent{frame, recs} → post 回编排者（所有权转移）
                  ▼
             InspectionOrchestrator::onRecognized(RecognizedEvent&)
               逐点判定/编码/上传 → 函数出口统一 release(frame) → markDone
```

规则：
- 一个结构体/队列消息持有帧时，**只有一个拥有者**；转移即移动语义（拷贝 `FrameHandle` 后由发送方放弃，不再 release）。
- 采图失败 `CapturedEvent.ok=false` 时 `frame` 无效，编排者直接按 skipped 计数，不 release 空句柄。
- 模糊帧重拍：采图单元在清晰度不达标时先 `release(fh)` 再抓下一张。
- 投递失败由发送方兜底：`CapturedEvent` / `RecognizedEvent` 入队失败（队列满/无接收者）时，采图/推理单元立即 `release` 自己持有的帧。
- 推理/采图单元收到 `epoch` 更旧的路线直接丢弃（此时尚未抓图，无帧可还）。

## 3. 队列背压与丢弃钩子

- `BoundedQueue`（mutex + `std::deque`）按元素条数封顶，满时按 `DropPolicy`：
  - `DISCARD_OLDEST`：淘汰队列里最旧的元素（先移出、解锁后再调用 discard hook），新元素入队并返回 true；
  - `DISCARD_NEWEST`：`tryPush` 返回 false，新元素未入队、归调用方；
  - `REJECT`：`tryPush` 返回 false，新元素未入队、归调用方（不是阻塞等待）。
- 队列可设 `setDiscardHook(fn)`：只有 `DISCARD_OLDEST` 淘汰旧元素时调用钩子；`tryPush` 返回 false 时队列不对新元素调用钩子，避免与调用方的兜底释放重复回收。
- 巡检链的钩子接线：
  - `InspectionOrchestrator::init`：入队淘汰旧消息时，若消息是 `CapturedEvent` / `RecognizedEvent`，归还其 `frame`；
  - `YyInferUnit::init`：入队淘汰旧请求时归还 `InferRequest::frame`。
- 也就是说：**带帧的消息只要可能被队列淘汰，就必须有对应的归还钩子**，否则槽位泄漏直至池耗尽；被 `REJECT` / `DISCARD_NEWEST` 拒绝的帧由发送方在 `post()!=0` 分支自行归还。

## 4. 任务代数 `epoch` 与作废

- 编排者维护 `epoch_`；每次 `abortRoutes()`（换批/停止前）自增，并通知各采图单元 `requestAbort()` + `setEpoch(epoch_)`。
- `RunRequest.epoch` 随路线下发；采图单元据此丢弃队列里更老的路线，避免上一单的图回流到新一单。
- 选任务/换 batch 时 `abortRoutes()` 会把未完成的 `pointTotal - judged - skipped` 计入 `abortedCount_`，再清空 `routes_`。
- `cmd/inspection-stop` → `requestStop()`：不阻塞等待，只置停止意图，采图单元在 preset/预置位边界退出。

## 5. 编排者状态的收口

- 每条路线一个 `RouteContext{route, judged, skipped, done}`；业务点成功/失败各加一，`snapshotOnly` 路径也计入 `judged`。
- `markDone(routeId)` 在该路线 `judged + skipped >= pointTotal` 时置 `done`；所有路线 `done` 后 `running_=false`、`phase_=DONE`。所有路线都缺采图单元时，`dispatchRoute()` 也会把缺失点数计入 `skipped` 后调用 `markDone()` 收口。
- 主线程轮询的 `phase()` / `reportCount()` / `processedCount()` / `abortedCount()` 与编排线程写入共用 `mtx_`，不再无锁读普通成员。
- 迟到/未知 `routeId` 的事件（已换批/已停止）在 `onRecognized` 入口直接归还帧并丢弃，不产生报告。
- 关键约束：`onCaptured` / `onRecognized` 的每条早退路径（无路线、缺标定、缺 preset 组）都必须先 `release` 帧。

## 6. 设备状态缓存（现状说明）

- `DeviceStatusCache` 用 `mutex` 保护一份 `DeviceStatus` 拷贝，`publish()/snapshot()` 都取同一把锁（版本号仍按 2 步长递增）。目前在设备 `open()/close()` 时写入一次；`heartbeat()` 仅由 `DeviceManager::startAll()/startHeartbeat()` 启动的线程调用，而当前应用装配未调用这两个入口。
- 唯一读者 `DeviceControlService::readSensor()` 目前无调用者。因此它当前不参与业务链路；保留与否待后续决定。