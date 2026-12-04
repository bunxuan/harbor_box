# RKNN 真实抓图回放

用 `C:\JyB\pwo\inspection\captured_presets` 的 71 张真实抓图，在 RK3588 盒子上跑
`YyCaptureUnit -> YyInferUnit -> InspectionJudge -> evt/inspection-report`，不连 NVR/PTZ。

## 组成

- `ReplayNvrDevice`（`driver.h/.cpp`）：实现 `IDevice + IPresetCamera`，把 `channel + presetSn`
  映射到 JPEG；`control(gotoPreset)` 只切当前预置位，`snapshot` 读图入 `FrameBlockPool` 并写 `FrameMeta`。
- `FrameMeta`（`driver.h`）：`bytesUsed/width/height/format/stride/tsMs`，固定 `FrameMeta[cap]`，
  不放大 JPEG 池；JPEG 仍是编码帧，解码后的 BGR 在推理线程内。
- `RknnInspector`（`rknn_inspector.h/.cpp`）：OpenCV 解码 + RKNN 推理 + YOLOv8 检测/分割后处理；
  对齐 Python 现役的 `meter_labels`、1280 灰度三通道、`YiBiao` 裁剪后指针分割、640 箱门/玻璃分支。
- `EccOffsetEstimator`（`ecc_offset_estimator.h/.cpp`）：采集层可注入的 ECC 平移估计；
  `PresetCapturer` 抓到清晰帧后调用，把 `dx/dy` 写回 `YyCaptureMeta`，判定层只扣一次。
- `iotbox_offset_probe`（`offset_probe.cpp`）：单张标准图/抓图的 ECC 探针，用于和 Python 对数。
- `iotbox_replay`（`replay_main.cpp`）：扫图、按 `calibration.json` 的 `busId` 建归一任务、
  设置 `camera.json` 的通道映射、起 3 个采集单元 + 1 个推理单元 + 编排器。

## 已验证

在 `ztl@192.168.31.253` 的 `/home/ztl/harbor_box_lab/build` 上：

```bash
./iotbox_replay \
  /home/ztl/harbor_box_lab/replay_images/captured_presets \
  /home/ztl/harbor_box_lab/replay_resources/calibration.json \
  /home/ztl/harbor_box_lab/replay_models.json \
  /home/ztl/harbor_box_lab/replay_resources/camera.json \
  /home/ztl/harbor_box_lab/replay_resources/standard
```

也可以用统一配置入口（推荐，和 `iotbox_inspect` 共用同一套 JSON）：

```bash
./iotbox_replay --config replay_resources/config.json \
  replay_images/captured_presets
```

结果（`docs/replay71.log`）：

- `images mapped: 71`，`executing 71 business point(s) from 3 channel(s)`
- 通道 1/2/3 分别 `29/22/20` 个预置位，全部 `judged ... total`
- `reports=71 processed=71 aborted=0`；接入 71 次 ECC 后实测 `elapsed=41769ms`
- 无 `frame pool full`、无 `no capture unit`、无模型加载失败
- 与无偏移版本对比：失败从 16 降到 15，`bus38` 由“未匹配”变为“灯灭”；
  `bus134` 仍失败，逐框 debug 为 `DengOFF 0.284 [496,715,568,839]`，属于模型没框到该 ROI，
  不是偏移符号问题
- 71 个物理位里 68 个 ECC 收敛，3 个不收敛（回退 `dx=dy=0`，不阻断采图）

单图核对 ECC：

```bash
IOTBOX_OFFSET_DEBUG=1 ./iotbox_replay ...   # 每张打印 cc/dx/dy
./iotbox_offset_probe \
  replay_resources/standard/24cce9104444953aec31c2d7da2d760ff015b4cc \
  replay_one/ch34020000001320000001_preset10_1777512413.jpg --json
# {"ok":true,"cc":0.77382948,"dx":-24.7161,"dy":10.7340,...}
```

同一对图在 Python `get_img_offset` 上得到 `cc=0.77382948 dx=-24.7161 dy=10.7340`，数值完全一致。

默认一个物理预置位只跑第一个业务点（对应 71 张图）。要展开 `calibration.json`
的全部 365 个业务点：

```bash
IOTBOX_REPLAY_ALL=1 IOTBOX_OFFSET_DEBUG=1 ./iotbox_replay ...
```

全量实测：`reports=363 processed=363 aborted=0 elapsed=362280ms`；
通道 1/2/3 分别为 `157 / 153(2 skipped) / 53`。通道 2 的 `preset18` 在回放无驻留节流下
遇到 `frame pool full`，等待 30s 后放弃 2 个同预置位业务点；这不是 ECC 偏移错误，
是回放把采图跑在推理前面暴露出的背压边界。

## 切生产

回放设备只替换设备层，采集/推理/判定/上报链路不动：

1. `ReplayNvrDevice` -> 真实 `NvrDevice`（ISAPI `gotoPreset` + `picture`）。
2. `replay_models.json` 的路径改成生产 `model.json` 里的 RK3568 模型路径，
   同时把 `RknnInspector` 的输入尺寸/标签按生产模型校准。
3. `camera.json`、`calibration.json`、NVR 地址/账号继续由生产配置注入。
4. 标准图目录（`calibration.json` 的 `standardImg` 文件所在目录）随 `config.json` 注入，
   由 `InspectionOrchestrator::setStandardRoot()` 拼成 `standardImg` 的完整路径；路径缺失时
   `EccOffsetEstimator` 返回失败，`dx/dy` 退化为 0，不阻断采图。

正式入口已经是 `iotbox_inspect`：`config.json` 一个入口递归装载
`camera.json/model.json/calibration.json/standard/`，再接真实 NVR + RKNN + HTTP 上报。
字段与命令见 `docs/app_config.md`。

## 边界

- `iotbox_inspect` 已接统一 JSON、真实 NVR、RKNN、HTTP 上报；但 MQTT 入站仍是
  `MqttEndpoint` 的骨架（`listen/connect` 返回成功，没有 paho 网络线程），所以当前生产
  运行方式是“配置文件 + task.json 喂一条命令”，不是常驻订阅 `/mengbian/intelligent/<sip>`。
- demo `main.cpp` / `IotBox::boot` 仍保留原来的 `IpcCameraDevice` 演示链路，不读配置；
  它现在是自检模式，不是生产入口。
- `test/models` 只有 `meter_v10`、`meter_pointer_v5`，没有 `box_open`、`broken_glass`、
  `light_switch`；箱门/玻璃分支已留接口，但没有生产模型时不会产出对应告警。
- `captured_presets` 没有 ground truth；这次验证的是“真实图能走完整条链路”，
  不是准确率。
- 回放没有真实云台 dwell，采图会跑在推理前面；`ReplayNvrDevice::snapshot` 在池满时等待，
  把 `FrameBlockPool` 是缓冲不是队列的边界显式暴露出来。
