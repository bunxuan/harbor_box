# RK3568/3588 边缘巡检盒子 — 软件框架源码（方案 C：媒体即设备）

配套《RK3568_3588边缘巡检盒子_软件架构设计_V1.0.docx》与 `docs/` 下的**完整 C++17 源码**（文档索引见 [docs/README.md](docs/README.md)：`architecture/` 为现行实现，`design-history/` 为历史设计存档）。
真实硬件/网络后端（NVR ISAPI / RKNN / MPP / RGA）通过 `IDevice`、`IFrameSource`、`IPlatformHal` 等接口接入；
巡检链已在 RK3588 上跑真实 NVR 抓图 + RKNN 推理，person 链（人员闯入/安全帽/跌倒）独立走 NVR HTTP 抓图 + 双模型。

## 目录结构

```
include/iotbox/          —— 各层接口 + 内联实现（按层分目录）
  core/           json.h 极简 JSON；common.h 统一类型；queues.h 队列；runtime.h Actor/运行时
  driver/         driver.h：IDevice / IFrameSource / FrameBlockPool / 设备与 HAL
  presentation/   presentation.h：L1 编解码、端点、Session、Auth、MessageBus、门面；yongyao_codec.h
  business/       business.h：L2 通用件（句柄/检测互转、流服务、检测单元、设备控制）+ 巡检编排/采集/推理/判定；inspection_judge.h
  business/inspection/  rknn_inspector.h：巡检四模型真机推理（依赖 L2 的 IInspector，故放 L2）
  business/person/      person_inspector.h（双模型人员检测）；person_orchestrator.h（常驻服务，编排者）；person_config.h
  config/         app_config.h：统一 config.json 装载
  vision/         image_codec.h（解码/JPEG/base64）/ clarity.h / report_image.h / ecc_offset.h / offset_estimator.h / yolo_detect.h / rknn_model.h

src/              —— 各层 .cpp 实现（与 include 同构，apps 放可执行入口）
  core/           json.cpp logx.cpp runtime.cpp
  driver/         driver.cpp
  presentation/   presentation.cpp curl_cli_http.cpp yongyao_codec.cpp
  business/       business.cpp inspection_judge.cpp
  business/inspection/  inspection_orchestrator.cpp inspection_route.cpp inspection_events.cpp inspection_units.cpp rknn_inspector.cpp
  business/person/      person_orchestrator.cpp person_inspector.cpp person_config.cpp
  config/         app_config.cpp
  vision/         image_codec.cpp clarity.cpp report_image.cpp ecc_offset.cpp yolo_detect.cpp rknn_model.cpp
  apps/           inspect_main.cpp replay_main.cpp lab_main.cpp config_dump.cpp offset_probe.cpp
                  inspection_assembly.{h,cpp}（inspect/lab 共用装配）
                  person_main.cpp person_probe.cpp

CMakeLists.txt    —— 静态库 iotbox / iotbox_vision / iotbox_rknn；入口 iotbox_inspect / iotbox_replay /
                    iotbox_lab / iotbox_config_dump / iotbox_offset_probe / iotbox_person_{main,lab,probe} / yongyao_test
config/           —— 统一配置目录：config.json + camera/model/calibration + standard/ + person_*.json
docs/             —— 文档索引 README.md；architecture/ 现行架构/消息流/资源生命周期；
                    design-history/ 历史设计存档；运行手册.md / app_config.md / person_probe 结果
```

## 构建与运行

> 完整版见 **[docs/运行手册.md](docs/运行手册.md)**：哪台机器能编出哪些目标、每个入口的完整命令行、MQTT 联调、板端部署、排障开关。下面是速查。

```bash
# 本机（标准库即可，部分 target 需要板端 OpenCV/RKNN）
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/iotbox_config_dump config/config.json     # 只验配置, 不起线程/不连设备

# 生产巡检入口（板端，需 OpenCV + RKNN）
./build/iotbox_inspect config/config.json task.json       # 一次性：跑一单就退（现场排障）
./build/iotbox_inspect config/config.json --mqtt          # 常驻：订阅 mqtt_topic，等平台下发

# 真 MQTT 客户端需 libmosquitto（apt install libmosquitto-dev）；Windows 无此库默认 OFF，端点保持空壳
cmake -B build -DIOTBOX_WITH_RKNN=ON -DIOTBOX_WITH_MQTT=ON

# 实验室单通道入口：同一套 config.json，只跑一个本地通道、报告只打印
./build/iotbox_lab config/config.json task.json [--synthetic] [--rknn] [--channel N]

# 人员业务入口（板端，需 OpenCV + RKNN）：常驻 / 跑 N 轮 / 只跑一轮
./build/iotbox_person_main config/person_main.json
./build/iotbox_person_main config/person_main.json --frames 10
./build/iotbox_person_main config/person_main.json --once --dry-run

# 离线回放真实图片（图片名须为 ch<通道SN>_preset<N>.jpg）
./build/iotbox_replay --config config/config.json <imageDir>

# ECC 单函数探针（有 OpenCV 就能编，Windows 不行）
./build/iotbox_offset_probe std.jpg capture.jpg --json

# 交叉编译到瑞芯微 aarch64（示例）
cmake -B build-arm -DCMAKE_TOOLCHAIN_FILE=toolchain-aarch64.cmake -DCMAKE_CXX_FLAGS="-mcpu=cortex-a76 -O2"
cmake --build build-arm -j
```

`iotbox_lab` 与 `iotbox_inspect` 共用 `AppConfig`（`config.json` + `camera/model/calibration/standard`），区别只在单通道、只打印：

装配（配置/NVR/Runtime/Orchestrator/Inspector/采图/推理单元）已抽到 `src/apps/inspection_assembly.{h,cpp}`，两个入口只剩参数解析、任务来源、报告出口三处差异；同一份 config 改行为只改装配一处。

- 默认 `MockInspector`：框直接取标定 ROI、`score=0.95`，**判定必命中，只验链路不验模型**，启动会打印该提示；
- 板端加 `--rknn` 才切 `RknnInspector`；没编 OpenCV/RKNN 时 `--rknn` 直接报错退出，不静默退回 Mock；
- 编了 `iotbox_vision` 就挂 `EccOffsetEstimator`，否则启动打印 `offset=DISABLED`，`dx/dy` 固定 0；
- `--synthetic` 不接 NVR，用合成帧跑链路（与 `--rknn` 互斥）。

组件级断言测试：`yongyao_test`（协议/判定/采图/执行单元全链路，50 项，退出码即结果）。

**日志落盘（可选）**：`config.json` 写 `log_file`（相对 config 目录，如 `"logs/inspect.log"`），`log_max_mb`（默认 10）、`log_backups`（默认 3）。控制台输出不变，同一行再追加到文件；文件行总带 `YYYY-MM-DD HH:MM:SS.mmm` 时间戳，超过上限自动滚动成 `.1/.2/.3`，父目录自动创建。不配则只输出控制台。落盘由 `logx::setFile()` 统一接管：`iotbox_inspect` 与核心运行时（business/presentation/driver/vision/person_inspector）的日志都走 `logx`，不再散落 `printf`；`iotbox_lab/person_probe` 这类实验入口仍直接打印。

**MQTT 下行（永耀平台 → 盒子）**：只有一种消息——整包巡检任务（`task_config[]`，每通道 `preset_algo[]` 只带 `preset_name/preset_id/preset_bus_id`），主题 `/mengbian/intelligent/<sip>`（`mqtt_topic` 可覆盖）。行为与 Python 版对齐：

- `retain` 消息一律丢弃（broker 会重放上一次任务，重放等于白跑一遍）；
- 一单没跑完又来一单 → 拒绝并记 `cmd/inspection rejected: busy`，不打断当前路线（要停用 `cmd/inspection-stop`）；
- 断线按 1s→30s 指数退避由库自动重连，`on_connect` 里重新订阅；QoS 默认 1（`mqtt_qos` 可改）；
- 报告不走 MQTT：仍按任务里的 `alarm_upload` POST。

## 设计要点速记

- 纵向操作系统式分层（L1 信令 / L2 业务 / L3 设备+数据），横向协议栈归一为 `Message`。
- 方案 C：信令在 L1，媒体协议（RTSP/GB28181/ONVIF）作为**虚拟设备驱动**下沉 L3，取帧统一走 `IDevice → grab() → FrameHandle`。
- 并发底座：冷热分层队列（同 `IQueue`）；业务单元是**常驻线程上的顺序处理者**，线程数在装配期由画像定死（唯 `DetectUnit` 多线程，N = NPU 核数）；单元之间只有一条路径——有界队列，过载靠 `DropPolicy` 丢帧而不是加线程；`DeviceStatusCache` 用 seqlock 无锁快照（只存状态不存消息）。
- 帧生命周期引用计数纪律：相机 `grab` 建帧 refs=1 → 流媒体 `retain` 入队后本地 `release`（净 refs=1）→ 检测消费后 `release`（归零回池）；`epoch` 保证被复用槽位的旧句柄操作全部作废。
- 为什么不做运行期伸缩/直通链路：帧的截止期是毫秒级，改线程数的生效时间也是毫秒级且会改拓扑；`DetectUnit` 的并行上限就是 NPU 核数（3），第 4 条线程只增加排队。需要"零入队"时，正确做法是把两个单元合并成一个，而不是引入同线程直调。
- 团队落地路径：先手写 SPSC 无锁环（内存序最小必修）→ 再块数组 → 后读 moodycamel/folly/boost/rte_ring；5 条硬规约进 code review。

## RK3588/aarch64 并发加固（V1.1 修订）

初版按 x86/强序心智写的并发，搬到 RK3588（Cortex-A76+A55，弱内存序）会暴露一批只有 ARM 才翻车的时序竞态。本次**按 aarch64 框架逐条加固**，接口与上层业务不动，只改并发实现与其注释。详见 [docs/design-history/交互下钻设计.md](docs/design-history/交互下钻设计.md) 第五节（历史存档）。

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
| `AuthService` | 设备 Token + 白名单 | 完整 JWT RBAC（对接云端） |

> 注：本机无 C++ 编译器与 LibreOffice，源码经 Python 静态校验（括号/包含守卫配平、跨头类型引用闭包、
> declared-vs-defined 抽查）保证结构自洽；端到端语义请在装有 GCC/Clang 的环境按上述命令编译确认。
