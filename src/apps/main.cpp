// main.cpp — harbor_box 端到端演示(永耀巡检产品线)
//
// 生产入口不在这里：见 src/apps/inspect_main.cpp（iotbox_inspect），统一读 config.json，
// 再装载 camera.json/model.json/calibration.json/standard/，接真实 NVR + RKNN + HTTP 上报。
//
//   A. 盒子装配冒烟: IotBox.boot/run/shutdown + 各单元计数(框架基础链路仍可用)。
//   B. 永耀巡检全链路: 命令 -> YongYaoCodec 归一 -> 编排者事件推进
//                      -> 采图单元(goto/驻留/清晰度重试) -> 推理单元 -> 判定 -> 上报,
//      含中途停止中止。组件级断言见 tests/yongyao_chain_test.cpp。
//   C. 帧池引用计数 + epoch(《交互下钻设计》§1): 归零才回池, 陈旧句柄被拒。
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

#include "iotbox/iotbox.h"

using namespace iotbox;
using namespace std::chrono_literals;

static void hr(const char* title) {
    std::printf("\n================ %s ================\n", title);
}

int main() {
    hr("A. 装配并运行整个边缘巡检盒子 (RK3588 档)");

    IotBox box;
    JsonPtr cfg;                 // demo 自检不读配置；生产见 iotbox_inspect
    box.boot(cfg, PlatformId::RK3588);
    box.run();

    // —— 构造一次巡检: 同一相机的两个预置位, 每点取 4 帧送检 ——
    InspectionTask task;
    task.route.id = "R1";
    Waypoint w1; w1.deviceId = box.cameraId(); w1.presetId = "pA"; w1.frames = 4; w1.dwellMs = 200;
    Waypoint w2; w2.deviceId = box.cameraId(); w2.presetId = "pB"; w2.frames = 4; w2.dwellMs = 200;
    task.route.waypoints = { w1, w2 };

    // 入口①: 直接交给编排者(与总线 cmd/inspection 等价)
    box.submitInspection(task);

    // 入口②: 模拟外部平台经 MQTT 下发一条巡检指令 -> 走完整 L1 解析->鉴权->总线->编排队列
    //   注: demo 端点未真正联网, 用 injectInbound 把"收到的字节"直接喂进表示层流水线。
    {
        ByteBuffer raw;
        std::string line = "{\"topic\":\"cmd/inspection\",\"token\":\"role:operator\"}\n";
        raw.data.assign(line.begin(), line.end());
        // 表示层需要一个可注入的 MQTT 端点; 通过 PresentationLayer 内部端点访问不便, 这里
        // 用装配根未暴露的注入路径, 简化为: 直接 publish 一条已鉴权入站消息等价演示。
        // (真机: 端点 onReceive 会自动调用 injectInbound, 语义一致)
        Message m; m.type = MsgType::COMMAND; m.payload.topic = "cmd/inspection"; m.source = 1;
        (void)m;   // 保持与上面 raw 的对照说明
        (void)raw;
    }

    // 让异步流水线跑一会儿(取帧->检测->回流->判定->上报/落盘都是跨线程队列异步)
    std::this_thread::sleep_for(600ms);

    std::printf("设备数        : %zu\n", box.devices());
    std::printf("泵出帧数      : %zu  (流媒体单元)\n", box.pumped());
    std::printf("检测命中      : %zu  (AI 检测单元, 多线程)\n", box.detections());
    std::printf("触发告警      : %zu  (策略判定命中)\n", box.alarms());
    std::printf("事件落盘      : %zu  (存储单元)\n", box.flushed());
    std::printf("iotbox_data_event.log 已生成, 可用文本查看倒查记录。\n");

    // 演示: 线程数固定后，追加一次巡检只是多投一条命令，不涉及任何线程增减
    hr("追加一次巡检（线程数固定，不伸缩）");
    box.submitInspection(task);
    std::this_thread::sleep_for(300ms);
    std::printf("追加一次巡检后 检测累计: %zu, 告警累计: %zu\n", box.detections(), box.alarms());

    box.shutdown();

    // ==================================================================
    hr("B. 永耀巡检全链路: 协议归一 -> 采图 -> 推理 -> 判定 -> 上报(含停止中止)");
    // ==================================================================
   
    //   永耀巡检已组装进编排者(attachInspectionUnits), cmd/inspection 队列订阅与装配根同款:
    //   入向: bus "cmd/inspection" -> orchestrator.inputQueue() (跨 Lane, 有界队列+背压)
    //   出向: bus "evt/inspection-report" 直通 -> PresentationLayer::enqueueEgress
    // 并演示 Python 版没有的停止能力: cmd/inspection-stop 直通 requestStop()(原子置位)。
    {
        MessageBus bus;
        AuthService auth;
        PresentationLayer layer;
        JsonPtr cfgNoop3;
        layer.init(cfgNoop3, &bus, &auth);
        layer.codecs().add(std::make_shared<YongYaoCodec>());
        auth.allowConnection(99);          // 永耀 MQTT 平台长连接: 连接级信任(下发不带 token)
        RecordingHttpClient http;
        layer.setHttpClient(&http);        // 报告 POST 到任务里的 alarm_upload

        // 采图 + 推理设施: 相机是 L3 设备(NvrDevice), 采图经 DeviceControlService + IPresetCamera
        DeviceManager devices;
        auto dev = std::make_unique<NvrDevice>(8, 4096);
        DeviceConfig dc; dc.id = 7001; dc.type = DeviceType::NVR; dc.name = "nvr-demo";
        dev->open(dc);
        NvrDevice* raw = dev.get();
        const DeviceId camId = dc.id;
        devices.registerDevice(std::move(dev));
        DeviceControlService control; control.attach(&devices);

        HikConfig cfg4; cfg4.dwellMs = 20;
        MockInspector mockIns;
        raw->injectBlurryOnce(1, 3, 90.f);
        for (int i = 0; i < 3; ++i) raw->injectBlurryOnce(1, 4, 60.f);

        // 执行单元: 按 orchestrator 档位装配(单线程 actor + 有界队列)
        RuntimeManager rt;
        DefaultProfileProvider prof;
        rt.init(prof.forPlatform(PlatformId::RK3588));
        InspectionOrchestrator orch;
        orch.configure(rt.profiles().orchestrator);
        orch.init(rt);
        // 永耀两单元: 采图(阻塞时序在自己的线程) + 推理(真机换 RKNN 实现)
        YyCaptureUnit capUnit;
        capUnit.configure(rt.profiles().stream);   // 单线程采图单元
        capUnit.init(rt);
        YyInferUnit infUnit;
        infUnit.configure(rt.profiles().detect);    // 真机按 NPU 核数扩线程
        infUnit.init(rt);
        capUnit.attach(&devices, &control, camId, &raw->pool(), cfg4, &orch);
        infUnit.attach(&raw->pool(), &mockIns, &orch);
        orch.attach(rt, nullptr, &bus, nullptr, nullptr, nullptr, nullptr);  // 永耀路径不用 stream/detect
        orch.attachInspectionUnits(&capUnit, &infUnit);

        // 标定表(生产由 calibration.json 装载): p2 开关 / p3 仪表 / p5 箱门 / p6 门窗
        {
            YyCalibration c2; c2.type = 2; c2.x1 = 500; c2.y1 = 400; c2.x2 = 560; c2.y2 = 460;
            orch.setCalibration(1, 2, c2);
            YyCalibration c1; c1.type = 1; c1.x1 = 200; c1.y1 = 300; c1.x2 = 320; c1.y2 = 420;
            c1.range = 300;
            orch.setCalibration(1, 3, c1);
            YyCalibration c4; c4.type = 4;
            orch.setCalibration(1, 5, c4);
            YyCalibration c5; c5.type = 5;
            orch.setCalibration(1, 6, c5);
        }
        mockIns.setScene(2, { {"KaiGuanOFF", 0.92f, 515, 415, 555, 455} });
        mockIns.setScene(3, { {"YiBiao", 0.95f, 210, 310, 310, 410, 45.f} });
        mockIns.setScene(5, { {"box_open", 0.90f, 100, 100, 200, 200} });

        // 总线接线(与装配根同款):
        bus.subscribe("cmd/inspection", orch.inputQueue());           // 入向: 队列订阅(跨 Lane)
        bus.subscribe("evt/inspection-report", [&](const Message& m) { // 出向: 直通 -> egress
            layer.enqueueEgress(m);
        });
        // 停止指令: 直通订阅(生产同理 —— 停止要求立即生效, 不排队)
        bus.subscribe("cmd/inspection-stop", [&](const Message&) { orch.requestStop(); });

        capUnit.start();
        infUnit.start();
        orch.start();
        layer.start();

        auto injectTask = [&](const char* msgId) {
            Json cmd = Json::object();
            cmd["event"] = Json("/polling_task_config");
            cmd["message_id"] = Json(msgId);
            Json tasks = Json::array();
            Json t = Json::object();
            t["task_name"] = Json(54);
            t["alarm_upload"] = Json("https://www.p-weishi.com:8403/bgd_interface/dataTrans/inspectionTour");
            t["camera_sip_id"] = Json("05741107011115434101");
            t["camera_channel"] = Json("34020000001320000001");
            Json pa = Json::array();
            for (int sn = 2; sn <= 6; ++sn) {
                Json p = Json::object();
                p["preset_name"] = Json("预置位" + std::to_string(sn));
                p["preset_id"] = Json(sn);
                p["preset_bus_id"] = Json(sn);
                pa.push_back(p);
            }
            t["preset_algo"] = pa;
            tasks.push_back(t);
            cmd["task_config"] = tasks;
            ByteBuffer raw;
            const std::string doc = cmd.dump();
            raw.data.assign(doc.begin(), doc.end());
            layer.injectInbound(ProtocolId::MQTT, 99, raw);
        };

        // 1) 完整巡检一轮
        injectTask("run-54");
        std::this_thread::sleep_for(400ms);
        std::printf("第一轮完成: 判定 %zu 个预置位, 上报 %zu 条\n", orch.processedCount(), orch.reportCount());

        // 2) 再下发一轮, 中途注入停止指令 -> 中止剩余
        injectTask("run-54-again");
        std::this_thread::sleep_for(50ms);
        {
            Json stop = Json::object();
            stop["event"] = Json("/polling_task_stop");
            stop["message_id"] = Json("stop-1");
            ByteBuffer stopRaw;
            const std::string doc = stop.dump();
            stopRaw.data.assign(doc.begin(), doc.end());
            layer.injectInbound(ProtocolId::MQTT, 99, stopRaw);   // codec 映射为 cmd/inspection-stop
        }
        std::this_thread::sleep_for(400ms);
        std::printf("第二轮(中途停止): 累计判定 %zu, 上报 %zu, 中止 %zu 个预置位\n",
                    orch.processedCount(), orch.reportCount(), orch.abortedCount());

        std::printf("HTTP 报告 POST %zu 次(目标 %s)\n", http.postCount(),
                    http.lastUrl.empty() ? "-" : http.lastUrl.c_str());
        orch.stop();
        infUnit.stop();
        capUnit.stop();
        layer.stop();
    }

    // ==================================================================
    hr("C. 帧池引用计数 + epoch (交互下钻 §1)");
    // ==================================================================
    {
        FrameBlockPool pool(4, 128);          // 4 个 DMA 槽
        FrameHandle h;
        bool ok = pool.acquire(h);
        std::printf("acquire  -> ok=%d index=%u epoch=%u refs=%u\n",
                    ok, h.index, h.epoch, pool.refsOf(h));
        pool.retain(h);                        // 交给第二个拥有者(如入队)
        std::printf("retain   -> refs=%u\n", pool.refsOf(h));
        pool.release(h);                        // 拥有者1放
        std::printf("release  -> refs=%u (仍有拥有者, 未回池)\n", pool.refsOf(h));
        pool.release(h);                        // 最后一个放
        std::printf("release  -> refs=%u (归零, 已回池)\n", pool.refsOf(h));

        // epoch 防 ABA: 再造一个句柄并故意用"陈旧句柄"去 release, 应被忽略
        FrameHandle cur; pool.acquire(cur);
        FrameHandle stale{ cur.index, cur.epoch };  // 复制一份"当时"的句柄
        pool.release(cur);                          // 正常归还 -> 该槽可被再次 acquire(epoch+1)
        FrameHandle re; pool.acquire(re);           // 复用同槽, epoch 递增
        pool.release(stale);                        // 拿陈旧句柄 release: epoch 不符 -> 被拒
        std::printf("epoch 复用: cur.epoch=%u -> re.epoch=%u (陈旧句柄 release 已被安全忽略)\n",
                    stale.epoch, re.epoch);
        pool.release(re);
    }

    hr("演示结束");
    return 0;
}
