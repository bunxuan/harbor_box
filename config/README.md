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
