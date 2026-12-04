# harbor_box 适配改造清单

> 目标：把 iotbox_arch 通用框架适配为承接「永耀智能巡检」业务的盒子程序。
> 参考实现：`C:\JyB\pwo\inspection`（Python 现役版），本目录 `py/yongyao-ptz-capture`（云台采集参考）。

## 永耀业务链路（现状，Python 版）

```
MQTT /mengbian/intelligent/<sip> 收 task_config
  → 每通道 fork 采图进程：goto_preset → 等10s → 抓图 → 清晰度<120重试(≤3次)
      → 对标准图算偏移 offset（同一预置位多算法复用一张图）
  → 推理进程：RKNN/YOLOv8 模型识别
  → 结果判定：
      type1 仪表 / type2 开关 / type3 按钮灯 → 标定框最近距离匹配（>60px 判失败）
      type4 box_open（箱门打开） / type5 broken（门窗破碎） → 类别直判
      YiBiao：指针角度 angle/90*range 换算读数
  → 组装 report（alarm_type: MeterPointerValue/SwitchValue/ButtonLightStatus/DoorOpen/GlassBroken）
  → POST alarm_upload（带 token 头），附压缩标注图
```

## 分层改造清单

### L1 表示层（presentation）— 需新增 1 个文件

| # | 改什么 | 说明 |
|---|---|---|
| 1.1 | ~~**新增 `YongYaoCodec`**~~ ✅ **已完成（M1）** | `include/iotbox/business/yongyao_codec.h` + `src/business/yongyao_codec.cpp`。下行：大括号配平分帧（容忍粘包/半包），`/polling_task_config` → 归一 `cmd/inspection`（蛇形→camelCase 任务树），未知事件透传 `evt/yongyao`；上行：归一报告 **snake_case 原样透传**（与现役 inspection assemble_report 字节级一致；曾按 py/ 其他项目文档误编为 camelCase，2026-12-01 已纠正）。演示段 C 在 main.cpp，含半包注入与 egress 异步上报验证 |
| 1.2 | MqttEndpoint 订阅 | 订阅主题 `/mengbian/intelligent/<config.sip>`，过滤 retain 消息（Python 版 `if not msg.retain` 的语义要保留） |
| 1.3 | **鉴权放行（M1 发现）** | 永耀下发命令不带 token/JWT，而 `PresentationLayer::injectInbound` 对未鉴权消息一律丢弃。需在装配根对平台 MQTT 链路放行（demo 用 `auth.allowDevice(0)` 演示），或给 MQTT 端点加"可信来源"策略 |

**永耀下发命令 → 归一映射表**（证据：真实下发 JSON + Python 现役代码）：

| 永耀 event | 入口 | 归一结果 | 状态 |
|---|---|---|---|
| `/polling_task_config` | MQTT `/mengbian/intelligent/<sip>` 或 HTTP `mqInspection` | `cmd/inspection` COMMAND + 任务树（task_count/tasks[]{taskName, alarmUpload, cameraSipId, cameraChannel, presetCount, presets[]}） | ✅ 已实现并验证 |
| `/polling_task_stop` | 推测同名 MQTT 事件（材料中未出现） | `cmd/inspection-stop` COMMAND | ⚠️ 已实现，待联调确认 |
| 其他 | — | `evt/yongyao` EVENT 透传（不静默丢弃） | 兜底 |

注：① 现役 Python 版只处理 task_config，无停止/取消逻辑；② payload 归一对 `algo_type` 缺失宽容（真实命令无此字段）；③ HTTP 入口与 MQTT 载荷相同，同一 codec 类注册到不同 ProtocolId 槽位即可复用。

### L2 业务层（business）— 改 3 处、新增 1 个文件

| # | 改什么 | 说明 |
|---|---|---|
| 2.1 | **`Preset` 结构扩展标定字段** | 增加 `presetSn`（本地真实预置位号）、`type`(1~5)、`x1/y1/x2/y2` 标定框、`range`（仪表量程）、`replaceText`（结果替换表）、`standardImg`（标准图标签）。对应 `calibration.json` 的字段，建议独立成 `Calibration` 结构挂在 Preset 上 |
| 2.2 | **`InspectionTask` ↔ 永耀命令映射** | 永耀一条命令 = 3 个子任务（3 通道）。映射：`task_name→schedule 触发`；`camera_sip_id+camera_channel→cameraSet`；`preset_algo[]→Route.waypoints`（每点 dwellMs≈10000，frames=1）。注意 `camera.json` 的 businessChannel→本地 channel 映射逻辑也要搬进来 |
| 2.3 | ✅ **已组装进编排者** — `InspectionOrchestrator::attachInspectionUnits()`：采图(PresetCapturer)/推理(IInspector→MockInspector/RKNN)/判定(InspectionJudge)/标定表(setCalibration) 全部装配进编排者本体；`handleNow` 按载荷形态分流（带 tasks[] → beginBatch 协议巡检；无载荷 → 原 Route/Waypoint 链）。原独立 InspectionExecutor 已退役删除。停止命令 requestStop() 直通中止。回归 42/42。 ~~`PolicyEngine` 换成巡检判定器~~ | 现在只有"类别+分数"规则，不满足需求。改为 `InspectionJudge`：① 距离匹配（识别框中心 vs 标定框中心 ≤60px，取最近）+ offset 偏移对齐；② type4/5 直判 box_open/broken；③ YiBiao 指针读数换算；④ type→alarm_type 映射与文案（开关上/下/左/右…、压板合/分、灯亮/灭等，全量搬 `convert_read_result`） |
| 2.4 | **新增 `ReportUploader`（L2 服务或挂 DeviceControlService）** | 按 `assemble_report` 格式组装 report（alarm_time_stamp 毫秒 / image base64 / alarm_item / preset_total / current_preset…），POST 到 `alarm_upload`（HTTPS + token 头 + verify=false）。发送前删除 report 内嵌 image（Python 版防日志过大的做法） |
| 2.5 | `Detection` 结构加字段 | `common.h` 的 Detection 加 `float angle`（指针角度，YiBiao 用）与置信度已有则不动。这是唯一动公共类型的点 |

### L3 驱动层（driver）— 需新增 2 个真实设备

| # | 改什么 | 说明 |
|---|---|---|
| 3.1 | **新增 `HikCaptureSource : IFrameSource`** | 海康/NVR 抓图设备（Python 版 `hik.py`：get_channels / goto_preset / capture HTTP 抓图）。仿真版 `RockchipHal` 不动，落真机时只换这个驱动内部实现。抓图后按 `nvr_capture_width/height` resize |
| 3.2 | `PtzDevice` 真实实现 | 对接海康 SDK 预置位控制；转向后由 Route 的 dwellMs 负责等待（替代 Python 里写死的 sleep(10)） |
| 3.3 | 采图清晰度重试 | 属于抓图策略：放 `HikCaptureSource` 内部（清晰度 <120 重试 ≤3 次，`get_img_clarity` 算法要移植） |

### 数据/装配层（data / iotbox.h / main.cpp）

| # | 改什么 | 说明 |
|---|---|---|
| 4.1 | 配置装载 | ✅ **已实现**：`app_config.h/.cpp` 以 `config.json` 为唯一入口，默认递归装载 `camera.json`、`model.json`、`calibration.json`、`standard/`；`camera/model/calibration` 路径和 `standard_dir` 可在主配置覆盖。`iotbox_config_dump` 可单独校验，`iotbox_inspect` 生产入口直接用 `AppConfig` |
| 4.2 | 帧池规格 | 300+ 预置位轮巡是长任务，FrameBlockPool 槽位数按并发通道数（3）配置即可；`frame_pool_slots/frame_pool_bytes` 可在 config.json 覆盖 |
| 4.3 | main.cpp | demo 的三段演示保留为自检模式；正式入口为 `src/apps/inspect_main.cpp`（`iotbox_inspect`），读统一 JSON 后接真实 NVR + RKNN + HTTP 上报 |

## 已知要修的业务 bug（移植时顺手修掉）

1. `smart_inspect_new.py` type 5 分支：`has_door_open = True` 应为 `has_broken = True`，目前**门窗破碎永远报"未检测到"**。
2. `process_result` 的 `success` 是跨预置位累加计数，report 里的 `preset_task_success` 语义失真，框架版建议按真实成功数统计。
3. 失败上报（`assemble_failure_report`）时 `alarm_value/desc` 全空，上游无法区分"识别不到"与"未配置"，建议补 message 字段。

## 建议里程碑

1. **M1 协议打通**：✅ **已完成** — YongYaoCodec 落地并编译通过，演示段 C 验证了半包注入→归一→总线→L2 打印、报告编码→egress 异步发送全链路。
2. **M2 仿真闭环**：✅ **已完成** — 新增 `include/iotbox/business/inspection_judge.h` + `src/business/inspection_judge.cpp`（判定器：type1/2/3 偏移对齐+最近距离匹配≤60px、type4/5 直判、YiBiao 指针换算、replaceText 替换表、type→alarm_type 文案全量移植，已修复 Python type5 bug #1 与失败报告 message 缺失 bug #3）。演示段 D 用 5 个仿真场景（开关匹配/仪表换算/箱门/门窗/距离超限）验证 `judge → assembleYyReport → YongYaoCodec::encode` 全链路，输出与 Python 版预期一致。
3. **M3 真机接入**：✅ **已收回设备层** — 不再维护独立 `hik_adapter`/`IHikApi`/`MockHikApi`；`NvrDevice` 在原有 L3 设备层内实现 `IPresetCamera` 能力（`snapshot` 产出帧 + 清晰度/偏移），`PresetCapturer` 只做时序：经 `DeviceControlService::control(..., "gotoPreset", args)` 串行下发 goto，再 `snapshot`、清晰度<120 重试≤3 次、帧入 `FrameBlockPool`、回位 1 号位。设备由 `DeviceManager` 注册与查找，永耀链不再持有独立相机模型。**真机落地**：在 `NvrDevice::snapshot` 内接 ISAPI digest 抓图（清晰度=Laplacian 方差、偏移=findTransformECC），上层时序零改动。
3.5 **全链路仿真**：✅ **已完成** — 演示段 F 把 M1/M2/M3 串成一次完整巡检：命令注入 → codec 归一 → bus `cmd/inspection` → 逐预置位【采图(含失焦重试/放弃) → mock 推理 → InspectionJudge 判定 → assembleYyReport → egress 线程 → 永耀报文】。5 预置位实测：4 成功上报（开关关/指针值150.00/箱门打开/门窗未破碎）、1 个模糊放弃跳过，识别框加云台回差 offset 再由判定器减回，验证偏移对齐真实生效。**真机替换点只剩两处**：`NvrDevice::snapshot` 接 ISAPI/SDK、mock 推理换成 DetectUnit 的 RKNN 输出。
3.6 **正式接线**：✅ **已完成（事件驱动版）** — 编排责任在 **InspectionOrchestrator**，采图/推理各是独立 WorkerUnit：`YyCaptureUnit`（整条 Route 一次入队，goto→驻留→抓图→清晰度重试，阻塞只在此线程）+ `YyInferUnit`（IInspector/RKNN）；编排者只做状态推进（beginBatch/dispatchRoute/onCaptured/onRecognized，每步毫秒级），事件链 cmd/yy-run → evt/yy-captured → cmd/yy-infer → evt/yy-recognized → 判定上报。epoch（任务代数）防陈旧结果串任务、陈旧帧自动归池；停止走 requestStop→abortRoutes，采图在 waypoint 边界退出。演示段 B 行为等价（4/5 上报、停止中止、egress 数吻合），回归 42/42。真机替换点：`NvrDevice::snapshot`（ISAPI/SDK）+ IInspector（RKNN 实现）；IotBox 装配暂留待 M4（当前由 demo/测试构造）。
4. **M4 上报联调**：ReportUploader 对接 `alarm_upload` 接口，与永耀平台联调。

## 本次复制说明

- 已从 `iotbox_arch` 复制：README.md、CMakeLists.txt、docs/、diagrams/、include/、src/、py/、_legacy/。
- **未复制**：`build/`、`build-cmake/`（50MB 编译产物，可随时重新构建）、`~$*.docx` 临时文件。
- `py/`（204MB）按原样保留，但属于**其他项目**，不是本产品的参考依据；永耀协议一切以 `C:/JyB/pwo/inspection` 现役实现 + 真实下发命令 JSON 为准。
