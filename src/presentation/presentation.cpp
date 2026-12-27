// presentation.cpp — L1 表示层实现：MQTT 入站 / 连接与主题鉴权 / MessageBus / HTTP 上报门面
#include "iotbox/presentation/presentation.h"
#include "iotbox/presentation/yongyao_codec.h"
#include "iotbox/core/logx.h"

#include <chrono>
#include <cstdlib>
#include <utility>

#if defined(IOTBOX_WITH_MQTT)
#include <mosquitto.h>
#endif

namespace iotbox {

// ==================================================================
//  MqttEndpoint — 真实客户端(libmosquitto)，L1 唯一网络入站
//    库线程收包 -> on_message -> deliver() -> PresentationLayer::injectInbound
//    首次连不上不算启动失败: loop_start 会在后台按 1s..30s 退避重连, on_connect 里重订阅。
// ==================================================================
namespace {
constexpr ConnId kMqttConnId = 99;      // 与 inspect_main 的 auth.allowConnection(99) 对齐
}

struct MqttEndpoint::Impl {
    MqttEndpoint* owner = nullptr;
    std::string host, clientId, username, password, topic;
    int port = 1883;
    int qos  = 1;
    std::vector<std::string> subs;
    std::atomic<bool> connected{false};
    std::atomic<std::size_t> retainedDropped{0};
    std::atomic<std::size_t> topicDropped{0};
    std::atomic<std::size_t> received{0};
#if defined(IOTBOX_WITH_MQTT)
    ::mosquitto* mos = nullptr;
#endif
};

MqttEndpoint::MqttEndpoint() : impl_(new Impl) { impl_->owner = this; }
MqttEndpoint::~MqttEndpoint() { close(); }

void MqttEndpoint::configure(const std::string& host, int port,
                             const std::string& clientId,
                             const std::string& username, const std::string& password,
                             const std::string& topic, int qos) {
    impl_->host     = host;
    impl_->port     = port > 0 ? port : 1883;
    impl_->clientId = clientId;
    impl_->username = username;
    impl_->password = password;
    impl_->qos      = qos < 0 ? 1 : qos;
    if (!topic.empty()) subscribeTopic(topic);
}

void MqttEndpoint::subscribeTopic(const std::string& t) {
    if (t.empty()) return;
    impl_->subs.push_back(t);
    impl_->topic = t;                                  // 只需一个主订阅主题, 保留最近的
#if defined(IOTBOX_WITH_MQTT)
    if (impl_->mos && impl_->connected.load()) {
        const int rc = mosquitto_subscribe(impl_->mos, nullptr, t.c_str(), impl_->qos);
        if (rc == MOSQ_ERR_SUCCESS) logx::info("mqtt", "subscribe %s qos=%d", t.c_str(), impl_->qos);
        else logx::warn("mqtt", "subscribe %s failed rc=%d (%s)", t.c_str(), rc, mosquitto_strerror(rc));
    }
#endif
}

bool MqttEndpoint::accepts(const std::string& topic) const {
    if (impl_->subs.empty()) return true;              // 未配订阅: 全收(demo/单测语义)
    for (const auto& s : impl_->subs)
        if (!topic.empty() && topic.rfind(s, 0) == 0) return true;
    return false;
}

bool MqttEndpoint::deliver(ConnId c, const std::string& topic, const ByteBuffer& b, bool retain) {
    if (retain) {
        impl_->retainedDropped.fetch_add(1);
        logx::info("mqtt", "drop retained message topic=%s (%zuB) -> 历史任务不重放",
                   topic.c_str(), b.data.size());
        return false;
    }
    if (!accepts(topic)) {
        impl_->topicDropped.fetch_add(1);
        logx::warn("mqtt", "drop foreign topic=%s (expect %s)",
                   topic.c_str(), impl_->topic.c_str());
        return false;
    }
    if (!recv_) return false;
    recv_(c, topic, b, false);
    return true;
}

#if defined(IOTBOX_WITH_MQTT)
void MqttEndpoint::onConnectCb(::mosquitto* mos, void* obj, int rc) {
    auto* impl = static_cast<Impl*>(obj);
    if (rc != 0) {
        logx::warn("mqtt", "connect refused rc=%d (%s); retrying in background",
                   rc, mosquitto_connack_string(rc));
        return;
    }
    impl->connected.store(true);
    logx::info("mqtt", "connected %s:%d as %s", impl->host.c_str(), impl->port,
               impl->clientId.c_str());
    if (!impl->topic.empty()) {
        const int r = mosquitto_subscribe(mos, nullptr, impl->topic.c_str(), impl->qos);
        if (r == MOSQ_ERR_SUCCESS)
            logx::info("mqtt", "subscribe %s qos=%d ok", impl->topic.c_str(), impl->qos);
        else
            logx::warn("mqtt", "subscribe %s failed rc=%d (%s)", impl->topic.c_str(), r,
                       mosquitto_strerror(r));
    }
}
void MqttEndpoint::onDisconnectCb(::mosquitto*, void* obj, int rc) {
    auto* impl = static_cast<Impl*>(obj);
    impl->connected.store(false);
    if (rc != 0) logx::warn("mqtt", "disconnected rc=%d (%s), will retry",
                            rc, mosquitto_strerror(rc));
}
void MqttEndpoint::onMessageCb(::mosquitto*, void* obj, const ::mosquitto_message* msg) {
    auto* impl = static_cast<Impl*>(obj);
    if (!msg || !impl->owner) return;
    impl->received.fetch_add(1);
    ByteBuffer b;
    b.data.assign(static_cast<const std::uint8_t*>(msg->payload),
                  static_cast<const std::uint8_t*>(msg->payload) + msg->payloadlen);
    logx::info("mqtt", "recv %zuB topic=%s qos=%d retain=%d",
               b.data.size(), msg->topic ? msg->topic : "-", msg->qos, msg->retain ? 1 : 0);
    impl->owner->deliver(kMqttConnId, msg->topic ? msg->topic : "", b, msg->retain != 0);
}
#endif

bool MqttEndpoint::connect(const std::string& addr) {
    if (impl_->host.empty()) return false;              // 没配 mqtt_ip: 保持空壳
#if !defined(IOTBOX_WITH_MQTT)
    logx::warn("mqtt", "not built with libmosquitto (IOTBOX_WITH_MQTT=OFF); %s:%d inert",
               impl_->host.c_str(), impl_->port);
    return false;
#else
    if (impl_->mos) return true;
    std::string h = impl_->host;
    int p = impl_->port;
    if (!addr.empty()) {
        const std::size_t colon = addr.rfind(':');
        if (colon != std::string::npos) {
            h = addr.substr(0, colon);
            p = std::atoi(addr.c_str() + colon + 1);
        } else {
            h = addr;
        }
    }
    static std::once_flag once;
    std::call_once(once, [] { mosquitto_lib_init(); });

    ::mosquitto* mos = ::mosquitto_new(impl_->clientId.empty() ? nullptr : impl_->clientId.c_str(),
                                          true, impl_.get());
    if (!mos) {
        logx::warn("mqtt", "mosquitto_new failed (clientId=%s)", impl_->clientId.c_str());
        return false;
    }
    if (!impl_->username.empty())
        mosquitto_username_pw_set(mos, impl_->username.c_str(), impl_->password.c_str());
    mosquitto_reconnect_delay_set(mos, 1, 30, true);    // 1s 起步指数退避, 上限 30s
    mosquitto_connect_callback_set(mos, &onConnectCb);
    mosquitto_disconnect_callback_set(mos, &onDisconnectCb);
    mosquitto_message_callback_set(mos, &onMessageCb);

    const int rc = mosquitto_connect(mos, h.c_str(), p, 60);
    if (rc != MOSQ_ERR_SUCCESS)
        logx::warn("mqtt", "initial connect %s:%d failed rc=%d (%s); background retry",
                   h.c_str(), p, rc, mosquitto_strerror(rc));
    impl_->mos = mos;
    const int lrc = mosquitto_loop_start(mos);
    if (lrc != MOSQ_ERR_SUCCESS) {
        logx::warn("mqtt", "loop_start failed rc=%d (%s)", lrc, mosquitto_strerror(lrc));
        mosquitto_destroy(mos);
        impl_->mos = nullptr;
        return false;
    }
    logx::info("mqtt", "client %s -> %s:%d topic=%s", impl_->clientId.c_str(), h.c_str(), p,
               impl_->topic.c_str());
    return true;
#endif
}

void MqttEndpoint::close() {
#if defined(IOTBOX_WITH_MQTT)
    if (impl_->mos) {
        mosquitto_disconnect(impl_->mos);
        mosquitto_loop_stop(impl_->mos, true);
        mosquitto_destroy(impl_->mos);
        impl_->mos = nullptr;
    }
#endif
    impl_->connected.store(false);
}

bool MqttEndpoint::enabled() const {
#if defined(IOTBOX_WITH_MQTT)
    return !impl_->host.empty();
#else
    return false;
#endif
}
bool MqttEndpoint::connected()       const { return impl_->connected.load(); }
std::size_t MqttEndpoint::retainedDropped() const { return impl_->retainedDropped.load(); }
std::size_t MqttEndpoint::topicDropped()    const { return impl_->topicDropped.load(); }
std::size_t MqttEndpoint::receivedCount()   const { return impl_->received.load(); }

// ==================================================================
//  MessageBus — mutex 保护订阅表，publish 锁内拷贝 handler 列表后出锁调用
// ==================================================================
void MessageBus::subscribe(const std::string& topic, Handler h) {
    std::lock_guard<std::mutex> g(mutex_);
    subscribers_[topic].push_back(std::move(h));
}
void MessageBus::subscribe(const std::string& topic, QueueHandle<Message> q) {
    if (!q) return;
    // 队列订阅 = 一个"把消息推进去"的回调: publish 不再需要知道队列的存在,
    // 换线程/背压由队列自身的 DropPolicy 决定, 与直通共用同一张订阅表。
    subscribe(topic, [q](const Message& m) { q->tryPush(Message(m)); });
}
void MessageBus::publish(const Message& m) {
    // 重入计数必须是每线程的: 共享计数会被无关线程顶高, 导致随机丢消息。
    // 只有 handler 里再 publish 同一主题才会累计, 超过 MAXR 直接丢弃而不是爆栈。
    static thread_local int  depth  = 0;
    static thread_local bool warned = false;
    std::vector<Handler> handlers;
    {
        std::lock_guard<std::mutex> g(mutex_);
        auto it = subscribers_.find(m.payload.topic);
        if (it == subscribers_.end()) return;
        handlers = it->second;                         // 只拷贝轻量 std::function，出锁后调用
    }
    for (const auto& h : handlers) {
        if (++depth > MAXR) {
            --depth;
            if (!warned) {                             // 每线程只喊一次, 避免刷屏
                warned = true;
                logx::warn("bus", "publish 重入超过 %d 层，丢弃 topic=%s"
                                  "（是不是 handler 里又发布了同一主题？）",
                           MAXR, m.payload.topic.c_str());
            }
            continue;
        }
        h(m);
        --depth;
    }
}
std::size_t MessageBus::subscriberCount(const std::string& topic) const {
    std::lock_guard<std::mutex> g(mutex_);
    auto it = subscribers_.find(topic);
    return it == subscribers_.end() ? 0 : it->second.size();
}

// ==================================================================
//  PresentationLayer — 装配 & 收包流水线（MQTT 入站 + YongYaoCodec + HTTP 上报）
// ==================================================================
PresentationLayer::PresentationLayer()
    : codec_(new YongYaoCodec()) {}

PresentationLayer::~PresentationLayer() = default;

void PresentationLayer::init(const JsonPtr& config, IMessageBus* bus, AuthService* auth) {
    bus_  = bus;
    auth_ = auth;
    // MQTT 是唯一真实入站: 从主配置取连接参数(与 app_config 的 mqtt_* 字段同名)
    if (config) {
        const Json& c = *config;
        const std::string host = c.at("mqtt_ip").asString("");
        if (!host.empty()) {
            const std::string sip = c.at("sip").asString("");
            std::string topic = c.at("mqtt_topic").asString("");
            if (topic.empty() && !sip.empty()) topic = "/mengbian/intelligent/" + sip;
            std::string cid = c.at("mqtt_client_id").asString("");
            if (cid.empty() && !sip.empty()) cid = "mengbian-" + sip;
            mqtt_.configure(host,
                            static_cast<int>(c.at("mqtt_port").asInt(1883)),
                            cid,
                            c.at("mqtt_username").asString(""),
                            c.at("mqtt_password").asString(""),
                            topic,
                            static_cast<int>(c.at("mqtt_qos").asInt(1)));
        }
    }
    mqtt_.onReceive([this](ConnId c, const std::string& topic, const ByteBuffer& b, bool retain) {
        injectInbound(c, topic, b, retain);
    });
}

void PresentationLayer::injectInbound(ConnId c, const ByteBuffer& raw) {
    injectInbound(c, std::string(), raw, false);
}

void PresentationLayer::trustInbound(const std::string& topicPrefix) {
    trustedTopics_.emplace_back(topicPrefix);
}

bool PresentationLayer::topicTrusted(const std::string& topic) const {
    if (topic.empty()) return false;
    for (const auto& prefix : trustedTopics_)
        if (topic.rfind(prefix, 0) == 0) return true;
    return false;
}

void PresentationLayer::injectInbound(ConnId c, const std::string& topic,
                                      const ByteBuffer& raw, bool retain) {
    // 1) 端点前置过滤: retain 消息是历史快照, 巡检命令绝不能重放(Python 版同款)
    if (retain) { ++retainedDropped_; return; }
    // 2) 喂字节, 处理粘包/半包；MQTT 单条 payload 通常一次解出完整 JSON
    codec_->feed(raw);
    Message m;
    while (codec_->decode(m)) {                         // 3) 一次 feed 可能解出多帧
        m.wireTopic = topic;
        m.retain    = retain;
        m.source    = c;                                // ★ 先赋来源连接, 再做鉴权
        // 4) 入站鉴权: 当前只有固定 MQTT 连接白名单 + 主题前缀信任
        if (auth_ && !auth_->checkConnection(c) && !topicTrusted(topic)) {
            ++unauthorizedDropped_;
            continue;
        }
        if (bus_) bus_->publish(m);                     // 5) 归一消息进总线 -> L2
    }
}

int PresentationLayer::report(const Message& m) {
    // 当前出站统一走 HTTP POST；任务级 egressUrl 优先（永耀 alarm_upload / 图片上传地址）。
    // 没有 egressUrl 就明确失败并告警，不再回落到 MQTT（MQTT 只收不发）。
    if (m.egressUrl.empty()) {
        logx::warn("", "[egress] drop topic=%s: no egressUrl (MQTT uplink unsupported)\n",
                   m.payload.topic.c_str());
        return -4;
    }
    if (!http_) {
        logx::warn("", "[egress] POST %s skipped: no http client configured\n",
                   m.egressUrl.c_str());
        return -3;                                  // 未配 HTTP 出站 -> 明确失败, 不静默
    }
    std::string body;
    if (m.payload.json) body = m.payload.json->dump();      // 已编码好的 snake_case JSON
    else body.assign(reinterpret_cast<const char*>(m.payload.bytes.data()), m.payload.bytes.size());
    const std::string token = m.egressToken.empty() ? reportToken_ : m.egressToken;
    const auto t0 = std::chrono::steady_clock::now();
    const int code = http_->post(m.egressUrl, token, body);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0).count();
    const std::string size = (body.size() >= 1024)
        ? std::to_string(body.size() / 1024) + "KB"
        : std::to_string(body.size()) + "B";
    // 每条上报一行结果: 报告数只代表"发出次数", 这一行才代表平台是否收下
    if (code >= 200 && code < 300) {
        logx::info("", "[egress] POST %s -> %d (%s, %lldms)\n",
                   m.egressUrl.c_str(), code, size.c_str(), static_cast<long long>(ms));
    } else {
        logx::info("", "[egress] POST %s FAILED code=%d (%s, %lldms)\n",
                   m.egressUrl.c_str(), code, size.c_str(), static_cast<long long>(ms));
    }
    return code;
}

// G-1 上报邮箱容量上限: 与"水位替代无限增长"硬规约一致, 满则丢最旧(告警上报允许极小概率丢旧值,
//   生产可改为落盘重试队列)。条数 1024 与总字节 16MiB 双封顶；单条超预算直接拒收并记 dropped。
static constexpr std::size_t EGRESS_CAP = 1024;
static constexpr std::size_t EGRESS_CAP_BYTES = PresentationLayer::egressByteCapacity();

static std::size_t estimateEgressBytes(const Message& m) {
    if (m.payload.json) return m.payload.json->dump().size();
    return m.payload.bytes.size();
}

void PresentationLayer::start() {
    mqtt_.connect("");
    // 起 T-Egress 上报消费线程: 总线直通只入队, 本线程负责 HTTP POST, 把网络 I/O 移出 L2 线程。
    if (!egressOn_.exchange(true)) {
        egressTh_ = std::thread(&PresentationLayer::egressLoop, this);
    }
}

void PresentationLayer::stopInbound() {
    mqtt_.close();
}

void PresentationLayer::stop() {
    stopInbound();
    // 先让 egress 线程退出等待, 再把残留邮箱项在本线程内同步排干, 避免丢最后几条上报。
    if (egressOn_.exchange(false)) {
        egressCv_.notify_all();
        if (egressTh_.joinable()) egressTh_.join();
    }
    for (;;) {
        Message m;
        {
            std::lock_guard<std::mutex> g(egressMtx_);
            if (egressQ_.empty()) break;
            egressBytes_ -= egressQ_.front().second;
            m = std::move(egressQ_.front().first);
            egressQ_.pop_front();
        }
        report(m);
    }
    {
        std::lock_guard<std::mutex> g(egressMtx_);
        egressBytes_ = 0;
    }
}

void PresentationLayer::enqueueEgress(const Message& m) {
    const std::size_t bytes = estimateEgressBytes(m);
    if (bytes > EGRESS_CAP_BYTES) {
        const std::size_t dropped = ++egressDropped_;
        logx::warn("", "[egress] single report %zu bytes exceeds mailbox budget %zu, dropping (total dropped %zu)\n",
                   bytes, EGRESS_CAP_BYTES, dropped);
        return;
    }
    {
        std::lock_guard<std::mutex> g(egressMtx_);
        while (!egressQ_.empty() &&
               (egressQ_.size() >= EGRESS_CAP || egressBytes_ + bytes > EGRESS_CAP_BYTES)) {
            egressBytes_ -= egressQ_.front().second;
            egressQ_.pop_front();                                  // 满则丢最旧(条数/字节双封顶)
            const std::size_t dropped = ++egressDropped_;
            logx::warn("", "[egress] mailbox full (bytes=%zu/%zu incoming=%zu), dropping oldest report (total dropped %zu)\n",
                       egressBytes_, EGRESS_CAP_BYTES, bytes, dropped);
        }
        egressQ_.emplace_back(m, bytes);                           // 拷一份入队, 所有权交给消费者
        egressBytes_ += bytes;
    }
    egressCv_.notify_one();                                          // 唤醒 egress 线程
}

void PresentationLayer::egressLoop() {
    for (;;) {
        Message m;
        {
            std::unique_lock<std::mutex> lk(egressMtx_);
            egressCv_.wait(lk, [this]{ return !egressOn_.load() || !egressQ_.empty(); });
            if (egressQ_.empty()) {
                if (!egressOn_.load()) break;                        // 停机且已排空 -> 退出
                continue;
            }
            egressBytes_ -= egressQ_.front().second;
            m = std::move(egressQ_.front().first);
            egressQ_.pop_front();
        }                                            // 出锁后再做慢操作(HTTP POST), 不阻塞生产者入队
        report(m);
    }
}

} // namespace iotbox