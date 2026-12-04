# 统一 JSON 配置

生产/回放/实验室入口不再各自拼路径。`config.json` 是唯一入口，同目录默认装载：

| 文件 | 作用 | 可覆盖键 |
|---|---|---|
| `config.json` | NVR、MQTT、抓图尺寸、报告地址、池规格 | — |
| `camera.json` | `businessChannel -> 本地 NVR channel` | `camera_config` |
| `model.json` | RKNN 模型路径、平台、阈值 | `model_config` |
| `calibration.json` | 365 条业务点（ROI/type/standardImg） | `calibration_config` |
| `standard/` | `standardImg` 标签对应的标准图目录 | `standard_dir` |

所有相对路径相对 `config.json` 所在目录解析；绝对路径原样使用。

本仓库的默认实例在 `harbor_box/config/`：

```text
config/
  config.json       # 模板，token/mqtt_password/nvr_password 为占位值
  camera.json
  model.json
  calibration.json
  standard/         # 71 张标准图
```

部署前把 `config.json` 里的 token、MQTT 密码、NVR 密码换成现场值；真实凭据没有从
`inspection/resources/config.json` 复制进 C++ 工程目录，避免凭据跟着源码走。

## config.json 示例

```json
{
  "token": "REPLACE_ME",
  "sip": "05741107011115434101",
  "mqtt_username": "admin",
  "mqtt_password": "",
  "mqtt_ip": "10.200.200.72",
  "mqtt_port": 8406,
  "nvr_username": "admin",
  "nvr_password": "CHANGE_ME",
  "nvr_ip": "10.35.48.51",
  "nvr_capture_width": 960,
  "nvr_capture_height": 540,
  "dwell_ms": 10000,
  "max_retries": 3,
  "clarity_threshold": 120,
  "frame_pool_slots": 24,
  "frame_pool_bytes": 524288,
  "camera_config": "camera.json",
  "model_config": "model.json",
  "calibration_config": "calibration.json",
  "standard_dir": "standard"
}
```

`nvr_synthetic` 可选，是旧 `NvrDevice` 合成链路开关；`iotbox_inspect` 会拒绝它，
因为合成帧不是 JPEG/BGR，不能直接喂 RKNN。生产用真实 NVR，本地无 NVR 时用 `iotbox_replay`。
`mqtt_topic` 可选，默认 `/mengbian/intelligent/<sip>`。

## 入口

```bash
# 只校验配置，不启动设备/线程
./iotbox_config_dump config/config.json

# 生产巡检：统一配置 + 一条永耀原始 task JSON
./iotbox_inspect config/config.json task.json

# 本地链路自检：不真的 POST 报告
./iotbox_inspect config/config.json task.json --dry-run

# 实验室单通道：同一套配置，只跑一个本地通道，报告只打印
./iotbox_lab config/config.json task.json --channel 1
./iotbox_lab config/config.json task.json --channel 1 --rknn     # 板端真实推理
./iotbox_lab config/config.json task.json --synthetic            # 无 NVR 冒烟
```

`iotbox_lab` 也走 `AppConfig`，不再手工读 `config.json + calibration.json`。
它的 Mock/真实推理、ECC 是否可用都在启动时打印，避免把“链路通”误读成“模型对”。

`iotbox_config_dump` 只打印摘要，不打印 token/password。

## 已验证

- Windows：`iotbox_config_dump config/config.json` 读出
  `camera=4 mapping, calibration=365 points, platform=rk3568`，标准图目录
  `config/standard` 下 71 个 `standardImg` 标签全部存在。
- 板端：同一入口读 replay 资源得到 `camera=4, calibration=365, platform=rk3588`；
  `iotbox_inspect replay_resources/config.json prod_task.json --dry-run` 跑完
  `p2` 单点：`processed=1 reports=1 aborted=0`。
- 非 dry-run 用本机 `POST /inspection` 服务验证 `CurlCliHttpClient`：
  服务端收到 `POST /inspection bytes 488 token replay`，返回 200。
- `iotbox_replay --config replay_resources/config.json replay_images/captured_presets`
  仍为 `reports=71 processed=71 aborted=0 elapsed=41683ms`，失败数保持 15。
