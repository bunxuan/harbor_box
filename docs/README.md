# 文档索引

> 本目录区分两类文档：**现行实现**（描述当前 `harbor_box` 代码）与**历史设计**（保留作设计演进记录，可能与代码不一致）。
> 具体接口、字段与行为以 `include/iotbox/`、`src/` 和实际配置为准。

## 现行文档

| 文档 | 内容 |
|---|---|
| [architecture/current-architecture.md](architecture/current-architecture.md) | 现行分层、模块、线程/队列模型、装配与入口、与旧设计的差异 |
| [architecture/message-flow.md](architecture/message-flow.md) | 外部协议 → codec → MessageBus → 巡检编排者 → 采图/推理单元 → 报告/上传 的完整消息流 |
| [architecture/resource-lifecycle.md](architecture/resource-lifecycle.md) | `FrameBlockPool` 引用计数与 `epoch`、帧句柄所有权、队列丢弃钩子、任务停止/换批 |
| [运行手册.md](运行手册.md) | 各平台能编哪些目标、入口命令行、MQTT 联调、板端部署 |
| [app_config.md](app_config.md) | `config.json` / `camera.json` / `model.json` / `calibration.json` 的键与装载规则 |
| [replay_rknn.md](replay_rknn.md) | 离线回放与 RKNN 验证说明 |
| [config.example.json](config.example.json) | 配置样例 |
| [巡视下发.txt](巡视下发.txt) / [永耀下发命令(1).json](永耀下发命令%281%29.json) | 平台下发报文样例（参考） |
| [replay_models.json](replay_models.json) / [person_probe/](person_probe/) | 回放模型记录与人员探测结果 |

## 历史设计（`design-history/`，不代表当前实现）

这些文档各自顶部都有警示横幅。保留原文便于追溯“为什么变成现在这样”，**不要按其中的类名/接口直接改代码**。

| 文档 | 原貌与现行差异 |
|---|---|
| [design-history/架构设计文档.md](design-history/架构设计文档.md) | 早期架构定稿（V1.0）：仍描述 `SpscRing`、`ILink` 双模链路、`DeviceStatusCache`、分阶段团队路线 |
| [design-history/类交互设计.md](design-history/类交互设计.md) | 早期类交互：含 `Lane` / `DirectLink` / `PresetManager` / `PolicyEngine` / 通用巡检链 |
| [design-history/交互下钻设计.md](design-history/交互下钻设计.md) | 早期并发机制下钻分析（帧池引用计数、seqlock 等）；部分结论已随实现调整 |
| [design-history/1.md](design-history/1.md) | 早期架构设计与系统机制分析 |
| [design-history/project_narrative.md](design-history/project_narrative.md) | 基于早期 `iotbox_arch` 项目的设计与反思记录 |

已移除的旧机制（如 `Lane`、`DirectLink`、`makeLink`、运行期 `resizeThreads` / 监控线程）见仓库根 [README.md](../README.md) 的“RK3588/aarch64 并发加固”一节。