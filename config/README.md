# config/

`harbor_box` 的默认统一配置目录。

```text
config.json        配置入口：NVR / MQTT / 抓图尺寸 / 报告地址 / 池规格
camera.json        业务通道 -> 本地 NVR 通道
model.json         RKNN 模型路径、platform、阈值
calibration.json   365 条业务点（ROI、type、standardImg）
standard/          71 张 standardImg 对应的标准图（现场数据，不入库；clone 后需自行放置）
```

启动：

```bash
./build/iotbox_config_dump config/config.json
./build/iotbox_inspect config/config.json task.json
./build/iotbox_replay --config config/config.json <imageDir>
```

`config.json` 中的 `token`、`mqtt_password`、`nvr_password` 是占位值；部署前替换为现场值。
真实凭据没有从 `inspection/resources/config.json` 复制进来，避免把现场 token/密码带进源码目录。

## 人员业务：哪路摄像头跑哪个模型

`person_main.json` 里 `models[]` 是全局模型池（路径、阈值只写一份），
`channels[].models` 只写名字，决定这一路跑哪几个：

```json
{
  "models": [
    {"name": "head_helmet", "path": "…/head_helmet_v1_3588.rknn",
     "input": 1280, "score_threshold": 0.75, "labels": ["head", "helmet"]},
    {"name": "fall", "path": "…/fall_3588.rknn",
     "input": 640, "labels": ["un_know", "fall"]}
  ],
  "channels": [
    {"channel": 1, "businessChannel": "34020000001320000001",
     "models": ["head_helmet"]},
    {"channel": 2, "businessChannel": "34020000001320000002",
     "models": ["head_helmet", "fall"]}
  ]
}
```

规则：

- **不写 `models`** → 该路跑全部（老配置不用改）
- **写空数组** → 启动报错（"一路都不跑"多半是写漏了）
- **名字拼错** → `open()` 阶段报错退出，不会静默少跑一个模型
- 启动时逐路打印，现场一眼能看到每路在跑什么：

```text
[person] ch=1 models: head_helmet
[person] ch=2 models: head_helmet, fall
```

注意单轮耗时：`head_helmet` 是 1280 输入、`fall` 是 640，前者贵不少。四路各自只跑一个模型，
比四路都跑两个模型快得多；如果某路只关心跌倒，就别让它跑 `head_helmet`。
