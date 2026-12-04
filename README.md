# RK3568/3588 边缘巡检盒子 — 软件框架源码（方案 C：媒体即设备）

配套《RK3568_3588边缘巡检盒子_软件架构设计_V1.0.docx》与 `docs/` 下三份设计文档的**完整 C++17 源码**。
头文件与实现仅依赖标准库 + 线程库即可编译运行；真实硬件/网络后端（Boost.Asio / ZLMediaKit / RKNN / MPP / RGA）
全部隔离在 `IPlatformHal`、`IDevice`、编解码器等接口之后，以软件仿真实现端到端跑通，生产落地时**只替换驱动内部实现，接口与上层不动**。

## 目录结构

```
include/iotbox/          —— 各层接口 + 内联实现（按层分目录）
  iotbox.h        伞形头（包含顺序即依赖方向） + 装配根 IotBox
  core/           json.h 极简 JSON；common.h 统一类型；queues.h 队列；runtime.h Actor/运行时
  driver/         driver.h：IDevice / IFrameSource / FrameBlockPool / 设备与 HAL
  presentation/   presentation.h：L1 编解码、端点、Session、Auth、MessageBus、门面
  business/       business.h：L2 编排/采集/推理/判定；yongyao_codec.h；inspection_judge.h
  data/           data.h：WriteTask + 时序/媒体/配置/事件日志 + StorageUnit
  config/         app_config.h：统一 config.json 装载
  vision/         ecc_offset.h / ecc_offset_estimator.h / offset_estimator.h / rknn_inspector.h

src/              —— 各层 .cpp 实现（与 include 同构，apps 放可执行入口）
  core/           json.cpp runtime.cpp iotbox.cpp
  driver/         driver.cpp
  presentation/   presentation.cpp curl_cli_http.cpp
  business/       business.cpp yongyao_codec.cpp inspection_judge.cpp
  data/           data.cpp
  config/         app_config.cpp
  vision/         ecc_offset.cpp ecc_offset_estimator.cpp rknn_inspector.cpp
  apps/           main.cpp lab_main.cpp config_dump.cpp inspect_main.cpp replay_main.cpp offset_probe.cpp

CMakeLists.txt    —— 静态库 iotbox + iotbox_demo / iotbox_config_dump / iotbox_inspect
config/           —— 统一配置目录：config.json + camera/model/calibration + standard/
docs/             —— 架构设计文档 / 类交互设计 / 交互下钻设计 / app_config.md
diagrams/         —— class_diagram.mmd（Mermaid 类图）
_legacy/          —— 早期单文件骨架存档（iotbox_skeleton.cpp / compile_check.cpp，仅备查）
```

## 构建与运行

```bash
# 本机（标准库即可，硬件后端为软件仿真）
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/iotbox_demo
./build/iotbox_config_dump config/config.json

# 生产巡检入口（板端，需 OpenCV + RKNN）
./build/iotbox_inspect config/config.json task.json

# 实验室单通道入口：同一套 config.json，只跑一个本地通道、报告只打印
./build/iotbox_lab config/config.json task.json [--synthetic] [--rknn] [--channel N]

# 交叉编译到瑞芯微 aarch64（示例）
cmake -B build-arm -DCMAKE_TOOLCHAIN_FILE=toolchain-aarch64.cmake -DCMAKE_CXX_FLAGS="-mcpu=cortex-a76 -O2"
cmake --build build-arm -j
```

`iotbox_lab` 与 `iotbox_inspect` 共用 `AppConfig`（`config.json` + `camera/model/calibration/standard`），区别只在单通道、只打印：

- 默认 `MockInspector`：框直接取标定 ROI、`score=0.95`，**判定必命中，只验链路不验模型**，启动会打印该提示；
- 板端加 `--rknn` 才切 `RknnInspector`；没编 OpenCV/RKNN 时 `--rknn` 直接报错退出，不静默退回 Mock；
- 编了 `iotbox_vision` 就挂 `EccOffsetEstimator`，否则启动打印 `offset=DISABLED`，`dx/dy` 固定 0；
- `--synthetic` 不接 NVR，用合成帧跑链路（与 `--rknn` 互斥）。

`iotbox_demo` 三段演示：

- **A · 盒子装配冒烟**：`IotBox.boot/run/shutdown`，打印设备数、泵帧数、检测命中、告警数、事件落盘数，并生成 `iotbox_data_event.log` 供质量倒查。
- **B · 永耀巡检全链路**：命令经 `YongYaoCodec` 归一 → 编排者事件推进 → `YyCaptureUnit`（goto/驻留/清晰度重试）→ `YyInferUnit` → `InspectionJudge` → 上报；含中途停止中止。
- **C · 帧池并发**：独立验证 `FrameBlockPool` 的 `acquire/retain/release` 引用计数归零回池，以及 `epoch` 复用后**陈旧句柄 release 被安全忽略（防 ABA）**。

组件级断言测试：`yongyao_test`（协议/判定/采图/执行单元全链路，47 项，退出码即结果）。

## 设计要点速记

- 纵向操作系统式分层（L1 信令 / L2 业务 / L3 设备+数据），横向协议栈归一为 `Message`。
- 方案 C：信令在 L1，媒体协议（RTSP/GB28181/ONVIF）作为**虚拟设备驱动**下沉 L3，取帧统一走 `IDevice → grab() → FrameHandle`。
- 并发底座：冷热分层队列（同 `IQueue`）；业务单元是**常驻线程上的顺序处理者**，线程数在装配期由画像定死（唯 `DetectUnit` 多线程，N = NPU 核数）；单元之间只有一条路径——有界队列，过载靠 `DropPolicy` 丢帧而不是加线程；`DeviceStatusCache` 用 seqlock 无锁快照（只存状态不存消息）。
- 帧生命周期引用计数纪律：相机 `grab` 建帧 refs=1 → 流媒体 `retain` 入队后本地 `release`（净 refs=1）→ 检测消费后 `release`（归零回池）；`epoch` 保证被复用槽位的旧句柄操作全部作废。
- 为什么不做运行期伸缩/直通链路：帧的截止期是毫秒级，改线程数的生效时间也是毫秒级且会改拓扑；`DetectUnit` 的并行上限就是 NPU 核数（3），第 4 条线程只增加排队。需要"零入队"时，正确做法是把两个单元合并成一个，而不是引入同线程直调。
- 团队落地路径：先手写 SPSC 无锁环（内存序最小必修）→ 再块数组 → 后读 moodycamel/folly/boost/rte_ring；5 条硬规约进 code review。

## RK3588/aarch64 并发加固（V1.1 修订）

初版按 x86/强序心智写的并发，搬到 RK3588（Cortex-A76+A55，弱内存序）会暴露一批只有 ARM 才翻车的时序竞态。本次**按 aarch64 框架逐条加固**，接口与上层业务不动，只改并发实现与其注释。详见 `docs/交互下钻设计.md` 第五节。

| 编号 | 修的是什么（弱序隐患 → 修订） |
|---|---|
| BLK-1 | 总线重入深度从共享计数改 `thread_local`（无关线程顶高会随机丢消息） |
| BLK-2 | 帧池 `epoch`+`refs` 打包进单个 64 位原子、`retain/release` 走单条 CAS（消除"查代后改引用"窗口给新帧漏加） |
| BLK-3 | 关停逆依赖：先 join 帧消费者线程，最后才拆相机/帧池（防对已析构池野指针 release） |
| S-1 | `SpscRing` 水位无符号相减加下溢保护、逐槽 seq 补 acquire/release 配对 |
| S-2 | `BlockArrayQueue` 增逐元素丢弃钩子并接线到检测队列（背压丢帧时归还帧槽，防池漏尽死锁） |
| S-3 | 检测引擎随活跃线程 lazily 伸缩（`thread_local` 专属 RKNN context + 原子游标按 NPU 核数轮询绑核，杜绝多线程共用 context） |
| S-4/S-5 | 设备成员（seq/online/姿态/计数/发布字节）原子化、`SensorDevice` 采样加锁、`DeviceManager` 改 `shared_mutex` 读写锁 |
| G-1 | 告警上报从"编排线程同步直通"改为投递表示层 `egress` 邮箱 + 独立上报线程（网络 I/O 不再阻塞巡检状态机） |
| G-2 | seqlock 补 release/acquire 栅栏 + 有界重试防活锁 |
| G-3 | SPSC `createQueue` 按 profile `blockSize` 定档选容量 |
| G-4 | `waitPop` 有界自旋后退避 `sleep`（防 `SCHED_FIFO` 饿死低功耗核/过热） |
| R-1 | 删除 `Lane` / `DirectLink`+看门狗 / `makeLink` / `resizeThreads` / 监控线程：三者互锁且运行期零调用，线程数与队列改由装配期定死，过载只走 `DropPolicy`（`runtime.h` 412→164 行；线程数 13→15 = 去掉 1 条监控线程 + 3 条检测线程真正开始运行） |
| R-2 | 修复 `DetectUnit` 线程从未真正启动：旧 `start()` 走 `resizeThreads` 而未置 `running_`，线程起来即退出，检测命中恒为 0（现为 7 帧中 2 帧命中） |
| R-3 | 帧池分配器由 tagged Treiber 空闲链改为 64 位空闲位图 + 单字 CAS：去掉每槽 `next` 与 ABA tag，把正确性论证收敛为一条不变量「位只能晚清」；并发压测 160 万次 acquire/retain/release 后 `inUse==0` |

> **仍须上板验证**：本机无 aarch64 编译器，上述修订经 Python 静态校验保证结构自洽，但弱序边角、真机 ThreadSanitizer 与老化只能交叉编译到 RK3588 后确认。另外 `FrameBlockPool` 的扁平 `vector` 槽是 dmabuf/DRM 缓冲的**软件等价物**——生产硬解是 **NV12 多平面 + stride 对齐的 dmabuf fd**，`map()`/`rga`/`mpp`/`npuRun` 需改为吃 fd/plane/stride（接口形状不变，只换驱动内部实现）。

## 真实实现 vs 软件仿真对照

| 位置 | 现状（仿真） | 生产替换点 |
|---|---|---|
| `RockchipHal::rgaTransform/mppDecode/npuRun` | 合成像素 / 每 3 帧报一个 "person" | 接 librga / MPP / RKNN API（注意：npuRun 不回收帧，由调用方 `release`） |
| `IpcCameraDevice::grab` | 写入合成帧 | RTSP 拉流 + 硬解写入 `FrameBlockPool` |
| `NvrDevice / PtzDevice / MqttChannelDevice` | 代表通道 / 指令回显 | GB28181 / ONVIF / MQTT SDK |
| `JsonLineCodec / IEndpoint` | 进程内注入入站消息 | Boost.Asio 承载 WebSocket/HTTP/MQTT |
| 四类 Store / `StorageUnit` | 追加文本文件 | SQLite/时序库/对象存储 |
| `AuthService` | 设备 Token + 白名单 | 完整 JWT RBAC（对接云端） |

> 注：本机无 C++ 编译器与 LibreOffice，源码经 Python 静态校验（括号/包含守卫配平、跨头类型引用闭包、
> declared-vs-defined 抽查）保证结构自洽；端到端语义请在装有 GCC/Clang 的环境按上述命令编译确认。
