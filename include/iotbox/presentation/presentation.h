// presentation.h — L1 表示层（MQTT 入站归一 + 事件总线 + 报告/图片 HTTP 出口）
//
// 当前现场只有一条永耀 MQTT 入站链路，所有上行结果走 HTTP POST。
//   入站：MqttEndpoint -> YongYaoCodec -> 连接/主题鉴权 -> MessageBus -> L2
//   出站：L2 报告 -> PresentationLayer::enqueueEgress -> 独立 egress 线程 -> IHttpClient
//
// 不再提前抽象通用 TCP/HTTP/WebSocket 端点、CodecRegistry 或 Session/RBAC；
// 未来出现第二种协议时，再按真实需求扩展对应实现。
#ifndef IOTBOX_PRESENTATION_H
#define IOTBOX_PRESENTATION_H

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "iotbox/core/common.h"
#include "iotbox/core/egress.h"      // IHttpClient / IImageUploader / IReportEgress
#include "iotbox/core/json.h"
#include "iotbox/core/messaging.h"   // IMessageBus 契约在 core，业务层只依赖它

// libmosquitto 的 C 类型：公共头不引 mosquitto.h
struct mosquitto;
struct mosquitto_message;

namespace iotbox {

class YongYaoCodec;   // 具体永耀协议解码器，由 PresentationLayer 持有

// ————————————————————————————————————————————————
//  MQTT 端点：唯一真实的网络入站（客户端语义：盒子主动连 broker）
//   编了 libmosquitto 且 configure() 配了 host 时，connect() 才建立真实连接；
//   否则保持惰性空壳，便于测试/离线模式。MQTT 只收不发，上行结果走 HTTP POST。
// ————————————————————————————————————————————————
class MqttEndpoint final {
public:
    // 收包回调: 带原始主题 + retain，由 L1 继续做 retain/topic/鉴权过滤。
    using RecvCb = std::function<void(ConnId, const std::string& topic, const ByteBuffer&, bool retain)>;

    MqttEndpoint();
    ~MqttEndpoint();
    MqttEndpoint(const MqttEndpoint&) = delete;
    MqttEndpoint& operator=(const MqttEndpoint&) = delete;

    bool connect(const std::string& addr = "");     // addr 为空时用 configure() 配的 host:port
    void close();
    void onReceive(RecvCb cb) { recv_ = std::move(cb); }

    // 装配期配置: config.json 的 mqtt_ip/mqtt_port/mqtt_username/mqtt_password/mqtt_topic/sip
    void configure(const std::string& host, int port,
                   const std::string& clientId,
                   const std::string& username, const std::string& password,
                   const std::string& topic, int qos);

    // 订阅与前置过滤：等价 Python 版 client.subscribe(topic) + if not msg.retain
    void subscribeTopic(const std::string& t);
    bool accepts(const std::string& topic) const;
    // 真实库回调/测试注入走这里：先过滤 retain/topic, 再进 L1 流水线
    bool deliver(ConnId c, const std::string& topic, const ByteBuffer& b, bool retain);

    bool enabled()   const;              // 配了 mqtt_ip 且编了库
    bool connected() const;
    std::size_t retainedDropped()  const;
    std::size_t topicDropped()     const;
    std::size_t receivedCount()    const;
private:
    struct Impl;                          // 库句柄/线程/状态藏在 cpp, 公共头不引 mosquitto.h
    static void onConnectCb(::mosquitto* mos, void* obj, int rc);
    static void onDisconnectCb(::mosquitto* mos, void* obj, int rc);
    static void onMessageCb(::mosquitto* mos, void* obj, const ::mosquitto_message* msg);
    std::unique_ptr<Impl> impl_;
    RecvCb recv_;
};

// ————————————————————————————————————————————————
//  入站身份校验：当前只校验 MQTT 连接白名单；主题前缀信任由 PresentationLayer 配置。
//  不做通用 Session/RBAC/JWT 框架，等真的出现多客户端/多角色再扩展。
// ————————————————————————————————————————————————
class AuthService final {
public:
    void allowConnection(ConnId cid) { connWhitelist_.insert(cid); }
    bool checkConnection(ConnId cid) const { return connWhitelist_.count(cid) != 0; }
private:
    std::set<ConnId> connWhitelist_;
};

// ————————————————————————————————————————————————
//  IHttpClient / IImageUploader / IReportEgress 契约在 core/egress.h；
//  这里只放 HTTP/图片上传的具体实现。
// ————————————————————————————————————————————————
class RecordingHttpClient final : public IHttpClient {
public:
    int post(const std::string& url, const std::string& token, const std::string& body) override {
        lastUrl = url; lastToken = token; lastBody = body;
        ++count;
        return 200;
    }
    std::size_t postCount() const { return count; }
    std::size_t count = 0;
    std::string lastUrl, lastToken, lastBody;
};

// 干跑/测试用图片上传实现：不写临时文件、不发网络，记录次数与最近一次元信息。
class RecordingImageUploader final : public IImageUploader {
public:
    int upload(const ImageUploadRequest& req) override {
        lastUrl = req.url;
        lastKind = req.kind;
        lastLen = req.len;
        lastPresetSn = req.presetSn;
        lastChannel = req.channel;
        ++count;
        return 200;
    }
    std::size_t count = 0;
    std::string lastUrl, lastChannel;
    int lastPresetSn = 0;
    std::size_t lastLen = 0;
    ImageUploadKind lastKind = ImageUploadKind::INSPECTION;
};

// 生产桥接：调用系统 curl（HTTPS 用 -k 兼容现场自签证书）。
// 只负责把已编码好的 JSON POST 出去并返回 HTTP 状态码；与 Python 的 requests.post 等价。
class CurlCliHttpClient final : public IHttpClient {
public:
    explicit CurlCliHttpClient(int timeoutSec = 10) : timeoutSec_(timeoutSec) {}
    int post(const std::string& url, const std::string& token, const std::string& body) override;
private:
    int timeoutSec_ = 10;
};

// 生产实现：写临时 .jpg 后用 curl -F 传；地址由调用方每次给（任务级可覆盖）。
class CurlCliImageUploader final : public IImageUploader {
public:
    explicit CurlCliImageUploader(int timeoutSec = 10) : timeoutSec_(timeoutSec) {}
    int upload(const ImageUploadRequest& req) override;
private:
    int timeoutSec_ = 10;
};

// ————————————————————————————————————————————————
//  统一消息总线: L1 与 L2 之间唯一通道(归一 Message 的发布/订阅)。
//  订阅主要发生在初始化阶段；用普通 mutex 保护订阅表，publish 在锁内拷贝一份
//  handler 列表后出锁调用，既避免 handler 内 subscribe/publish 死锁，也不引入 COW 复杂度。
// ————————————————————————————————————————————————
class MessageBus final : public IMessageBus {
public:
    void subscribe(const std::string& topic, Handler h) override;
    void subscribe(const std::string& topic, QueueHandle<Message> q) override;
    void publish(const Message& m) override;
    std::size_t subscriberCount(const std::string& topic) const;
private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, std::vector<Handler>> subscribers_;
    static constexpr int MAXR = 8;   // 允许的最大重入层数(每线程)
};

// ————————————————————————————————————————————————
//  表示层门面: 装配 MQTT 入站、归一、鉴权、总线和 HTTP 上报线程。
// ————————————————————————————————————————————————
class PresentationLayer final : public IReportEgress {
public:
    PresentationLayer();
    ~PresentationLayer() override;
    PresentationLayer(const PresentationLayer&) = delete;
    PresentationLayer& operator=(const PresentationLayer&) = delete;

    void init(const JsonPtr& config, IMessageBus* bus, AuthService* auth);  // 配置 MQTT + 绑总线/鉴权
    void start();                                                            // 起 MQTT 连接 + egress 线程
    void stopInbound();                                                      // 只停入站(MQTT)，保留 egress 排空
    void stop();

    // 测试/离线注入: 模拟 MQTT 收到完整 payload（无主题 / 带主题）
    void injectInbound(ConnId c, const ByteBuffer& raw);
    void injectInbound(ConnId c, const std::string& topic,
                       const ByteBuffer& raw, bool retain = false);

    // 平台链路信任：该主题前缀匹配的 MQTT 消息免连接白名单（永耀下发无 token）
    void trustInbound(const std::string& topicPrefix);
    // 注入 HTTP 出站实现(生产 libcurl；测试 RecordingHttpClient)
    void setHttpClient(IHttpClient* c) { http_ = c; }
    void setReportToken(const std::string& t) { reportToken_ = t; }

    // 上报出口：只走 HTTP POST；egressUrl 为空明确失败，不再静默回落到空 MQTT send。
    int  report(const Message& m);
    // 异步上报入队：发布者线程只拷进邮箱，egress 线程负责 HTTP POST。
    void enqueueEgress(const Message& m) override;

    // 观测: 被前置丢弃的消息分类计数
    std::size_t retainedDropped()   const { return retainedDropped_; }
    std::size_t unauthorizedDropped() const { return unauthorizedDropped_; }
    std::size_t egressDropped()     const { return egressDropped_; }
    std::size_t egressQueuedBytes() const {
        std::lock_guard<std::mutex> g(egressMtx_);
        return egressBytes_;
    }
    static constexpr std::size_t egressByteCapacity() { return 16u * 1024u * 1024u; }  // 16 MiB
private:
    void egressLoop();
    bool topicTrusted(const std::string& topic) const;

    MqttEndpoint       mqtt_;
    std::unique_ptr<YongYaoCodec> codec_;
    IMessageBus*       bus_ = nullptr;   // 到 L2 的唯一通道(不拥有)
    AuthService*       auth_ = nullptr;  // 入站鉴权(不拥有)
    IHttpClient*       http_ = nullptr;  // HTTP 出站(不拥有)
    std::string        reportToken_;     // 默认上报 token(任务级 token 优先)
    std::vector<std::string> trustedTopics_;   // 免连接白名单的主题前缀
    std::atomic<std::size_t> retainedDropped_{0};
    std::atomic<std::size_t> unauthorizedDropped_{0};

    // 上报邮箱: 生产者=总线直通(任意线程), 消费者=egress 线程, 互斥+条件变量解耦。
    //   条数(1024)与总字节(16MiB)双封顶，避免 base64 报告把内存撑爆。
    mutable std::mutex      egressMtx_;
    std::condition_variable egressCv_;
    std::deque<std::pair<Message, std::size_t>> egressQ_;
    std::size_t             egressBytes_ = 0;
    std::atomic<bool>       egressOn_{false};
    std::atomic<std::size_t> egressDropped_{0};
    std::thread             egressTh_;
};

} // namespace iotbox

#endif // IOTBOX_PRESENTATION_H