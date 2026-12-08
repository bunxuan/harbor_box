// presentation.cpp — L1 表示层实现：codec 攒包解析 / 端点管理 / 会话清理 / 鉴权 / 混合分派总线 / 门面
#include "iotbox/presentation/presentation.h"
#include "iotbox/core/logx.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>

#if defined(IOTBOX_WITH_MQTT)
#include <mosquitto.h>
#endif

namespace iotbox {

// ==================================================================
//  JsonLineCodec — 行分帧: feed 攒粘包/补半包, decode 逐条取整帧
// ==================================================================
int JsonLineCodec::feed(const ByteBuffer& chunk) {
    // 把任意切分的原始字节追加进内部缓冲; 一次 feed 可能带来 0~多条完整帧。
    // 生产 MQTT/HTTP 的 codec 里, 这里是"按协议头长度字段切帧", 语义相同。
    buf_.append(reinterpret_cast<const char*>(chunk.data.data()), chunk.data.size());
    return static_cast<int>(chunk.data.size());   // 全部字节已吞入缓冲
}
bool JsonLineCodec::decode(Message& out) {
    const std::size_t nl = buf_.find('\n');        // 一条消息 = 一行
    if (nl == std::string::npos) return false;     // 尚无完整帧(半包), 等下一次 feed
    std::string line = buf_.substr(0, nl);         // 取到换行前
    buf_.erase(0, nl + 1);                         // 消费掉这一行
    // 去掉首尾空白
    while (!line.empty() && std::isspace(static_cast<unsigned char>(line.front()))) line.erase(line.begin());
    while (!line.empty() && std::isspace(static_cast<unsigned char>(line.back())))  line.pop_back();
    if (line.empty()) return decode(out);          // 空行: 递归取下一条

    JsonPtr j = Json::parse(line);
    if (!j) return false;                          // 非法 JSON: 丢该帧(生产应计数告警)
    out = Message{};
    out.type = MsgType::COMMAND;
    out.origin = proto_;
    out.payload.topic = (*j)["topic"].asString("cmd/unknown");
    out.payload.json  = j;
    // 约定 topic 以 "evt/" 开头的入站视作事件上报回执
    if (out.payload.topic.rfind("evt/", 0) == 0) out.type = MsgType::EVENT;
    return true;
}
bool JsonLineCodec::encode(const Message& m, ByteBuffer& out) {
    Json obj = Json::object();
    obj["topic"] = Json(m.payload.topic);          // 归一主题
    if (m.payload.json) obj["body"] = *m.payload.json;   // 结构化载荷内联
    obj["ts"] = Json(static_cast<std::int64_t>(m.timestamp));
    const std::string s = obj.dump() + "\n";       // 行分帧出口
    out.data.assign(s.begin(), s.end());
    return true;
}

// ==================================================================
//  MqttEndpoint — 真实客户端(libmosquitto)
//    库线程收包 -> on_message -> deliver() -> 本层 injectInbound 流水线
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
    std::atomic<std::size_t> sent{0};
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

int MqttEndpoint::send(ConnId, const ByteBuffer&) {
    impl_->sent.fetch_add(1);        // 平台不上行走 MQTT; 仅保留观测计数
    return 0;
}

bool MqttEndpoint::enabled() const {
#if defined(IOTBOX_WITH_MQTT)
    return !impl_->host.empty();
#else
    return false;
#endif
}
bool MqttEndpoint::connected()       const { return impl_->connected.load(); }
std::size_t MqttEndpoint::sentCount()       const { return impl_->sent.load(); }
std::size_t MqttEndpoint::retainedDropped() const { return impl_->retainedDropped.load(); }
std::size_t MqttEndpoint::topicDropped()    const { return impl_->topicDropped.load(); }
std::size_t MqttEndpoint::receivedCount()   const { return impl_->received.load(); }

// ==================================================================
//  EndpointManager
// ==================================================================
void EndpointManager::startAll() {
    for (auto& e : list_) {
        // 生产: e->listen(addr) 或 e->connect(addr); demo 视为已就绪
        if (!e->listen("")) e->connect("");
    }
}
void EndpointManager::stopAll() { for (auto& e : list_) e->close(); }
IEndpoint* EndpointManager::byProtocol(ProtocolId p) {
    for (auto& e : list_) if (e->protocol() == p) return e.get();
    return nullptr;
}

// ==================================================================
//  SessionManager — 清理超时未心跳的会话
// ==================================================================
void SessionManager::sweepExpired(std::int64_t now, std::int64_t ttlMs) {
    std::lock_guard<std::mutex> g(mtx_);
    for (auto it = sessions_.begin(); it != sessions_.end();) {
        if (now - it->second.lastHeartbeat > ttlMs) it = sessions_.erase(it);  // 过期 -> 删
        else ++it;
    }
}

// ==================================================================
//  AuthService — 设备白名单 + 极简 jwt(演示)
// ==================================================================
bool AuthService::checkDeviceToken(const Message& m) {
    // 约定: 设备消息 source 携带 DeviceId, 命中白名单即通过(生产加时间戳签名/HMAC 防重放)
    return std::find(deviceWhitelist_.begin(), deviceWhitelist_.end(), m.source) != deviceWhitelist_.end();
}
bool AuthService::checkJwt(const std::string& token, Permission& outRole) {
    // 演示格式: "role:admin" / "role:operator" ...  生产换真实 JWT 验签
    if (token.rfind("role:", 0) != 0) return false;
    const std::string r = token.substr(5);
    if (r == "admin")         outRole = Permission::ADMIN;
    else if (r == "operator") outRole = Permission::OPERATOR;
    else if (r == "control")  outRole = Permission::CONTROL;
    else if (r == "read")     outRole = Permission::READ;
    else return false;
    return true;
}

// ==================================================================
//  MessageBus — 混合分派(同Lane直通/跨Lane入队) + COW 无锁读 + 重入深度保护
//  见《交互下钻设计.md》§3.3
// ==================================================================
// 写订阅: COW——复制旧表 + 追加新项, 原子换指针; 读者永远持一份不可变快照, 无锁遍历。
void MessageBus::subscribe(const std::string& topic, Handler h) {
    std::lock_guard<std::mutex> g(mapMtx_);
    auto old = table_[topic];
    auto nv  = std::make_shared<std::vector<Sub>>();
    if (old) *nv = *old;                              // 拷旧订阅
    nv->push_back(Sub{ std::move(h), nullptr, true });// 新: 直通
    table_[topic] = nv;
}
void MessageBus::subscribe(const std::string& topic, QueueHandle<Message> q) {
    std::lock_guard<std::mutex> g(mapMtx_);
    auto old = table_[topic];
    auto nv  = std::make_shared<std::vector<Sub>>();
    if (old) *nv = *old;
    nv->push_back(Sub{ nullptr, std::move(q), false });// 新: 队列(跨 Lane)
    table_[topic] = nv;
}
MessageBus::Subs MessageBus::snapshot(const std::string& topic) const {
    std::lock_guard<std::mutex> g(mapMtx_);           // 仅在"取指针"这一瞬持锁
    auto it = table_.find(topic);
    return it == table_.end() ? nullptr : it->second;  // 之后遍历都在快照上, 不阻塞写者
}
void MessageBus::publish(const Message& m) {
    if (!m.timestamp) { /* 允许 0 时间戳, 交给调用方 */ }
    // BLK-1: 每线程独立重入计数(而非共享 atomic), 避免并发 publish 互相顶高深度导致随机丢消息。
    static thread_local int depth = 0;
    Subs subs = snapshot(m.payload.topic);             // 无锁读快照
    if (!subs) return;
    for (const auto& s : *subs) {
        if (s.direct) {
            // 直调分支: 重入深度保护, 超限则若有队列就转投队列, 否则丢弃(防递归爆栈)
            if (++depth > MAXR) {
                --depth;
                if (s.queue) s.queue->tryPush(Message(m));
                continue;
            }
            if (s.handler) s.handler(m);
            --depth;
        } else {
            // 队列分支: 交给对方 Lane 的输入队列, 按 topic 建队列时已定 DropPolicy
            if (s.queue) {
                Message copy = m;                      // 入队拷一份, 保证所有权独占
                s.queue->tryPush(std::move(copy));
            }
        }
    }
}
std::size_t MessageBus::subscriberCount(const std::string& topic) const {
    Subs subs = snapshot(topic);
    return subs ? subs->size() : 0;
}

// ==================================================================
//  PresentationLayer — 装配 & 收包流水线
// ==================================================================
void PresentationLayer::init(const JsonPtr& config, IMessageBus* bus, IAuthService* auth) {
    bus_  = bus;
    auth_ = auth;
    // 注册信令 codec(演示统一用行分帧 JSON; 生产每种协议各自实现)
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::MQTT));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::HTTP));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::WEBSOCKET));
    codecs_.add(std::make_shared<JsonLineCodec>(ProtocolId::PRIVATE_TCP));
    // 建四类信令端点并接到收包流水线
    auto mqtt = std::make_shared<MqttEndpoint>();
    // MQTT 是唯一真客户端: 从主配置取连接参数(与 app_config 的 mqtt_* 字段同名)
    if (config) {
        const Json& c = *config;
        const std::string host = c.at("mqtt_ip").asString("");
        if (!host.empty()) {
            const std::string sip = c.at("sip").asString("");
            std::string topic = c.at("mqtt_topic").asString("");
            if (topic.empty() && !sip.empty()) topic = "/mengbian/intelligent/" + sip;
            std::string cid = c.at("mqtt_client_id").asString("");
            if (cid.empty() && !sip.empty()) cid = "mengbian-" + sip;
            mqtt->configure(host,
                            static_cast<int>(c.at("mqtt_port").asInt(1883)),
                            cid,
                            c.at("mqtt_username").asString(""),
                            c.at("mqtt_password").asString(""),
                            topic,
                            static_cast<int>(c.at("mqtt_qos").asInt(1)));
        }
    }
    auto http = std::make_shared<HttpEndpoint>();
    auto ws   = std::make_shared<WebSocketEndpoint>();
    auto tcp  = std::make_shared<TcpEndpoint>();
    // 四个端点是不同具体类型, 必须先收敛成 IEndpoint 基类指针数组再遍历
    // (直接写 {mqtt, http, ws, tcp} 会因类型不同而推导失败)。
    const std::shared_ptr<IEndpoint> eps[] = {mqtt, http, ws, tcp};
    for (const auto& e : eps) { endpoints_.add(e); wireEndpoint(e); }
    (void)config;
}
void PresentationLayer::wireEndpoint(const std::shared_ptr<IEndpoint>& e) {
    const ProtocolId p = e->protocol();
    // 收包回调: 把"原始主题 + 字节 + retain"交给按协议的 codec, 攒包解析后 publish 到总线。
    IEndpoint* raw = e.get();
    raw->onReceive([this, p](ConnId c, const std::string& topic, const ByteBuffer& b, bool retain) {
        injectInbound(p, c, topic, b, retain);
    });
}
void PresentationLayer::injectInbound(ProtocolId p, ConnId c, const ByteBuffer& raw) {
    injectInbound(p, c, std::string(), raw, false);
}
void PresentationLayer::trustInbound(ProtocolId p, const std::string& topicPrefix) {
    trusted_.emplace_back(p, topicPrefix);
}
bool PresentationLayer::topicTrusted(ProtocolId p, const std::string& topic) const {
    if (topic.empty()) return false;
    for (const auto& t : trusted_)
        if (t.first == p && topic.rfind(t.second, 0) == 0) return true;
    return false;
}
void PresentationLayer::injectInbound(ProtocolId p, ConnId c, const std::string& topic,
                                       const ByteBuffer& raw, bool retain) {
    // 1) 端点前置过滤: retain 消息是历史快照, 巡检命令绝不能重放(Python 版同款)
    if (retain) { ++retainedDropped_; return; }
    IProtocolCodec* codec = codecs_.get(p, CodecDir::INBOUND);
    if (!codec) return;
    codec->feed(raw);                                   // 2) 喂字节, 处理粘包/半包
    Message m;
    while (codec->decode(m)) {                          // 3) 一次 feed 可能解出多帧
        m.wireTopic = topic;
        m.retain    = retain;
        m.source    = c;                                // ★ 先赋来源连接, 再做鉴权(旧实现顺序相反)
        Session& sess = sessions_.create(c);
        sess.lastHeartbeat = m.timestamp;
        if (auth_ && !sess.authed) {
            Permission role = Permission::NONE;
            const std::string tok = m.payload.json ? (*m.payload.json)["token"].asString("") : "";
            if (auth_->checkConnection(c)) { sess.authed = true; sess.role = Permission::OPERATOR; }
            else if (auth_->checkJwt(tok, role)) { sess.authed = true; sess.role = role; }
            else if (auth_->checkDeviceToken(m)) { sess.authed = true; sess.role = Permission::READ; }
        }
        // 平台长连接可只按"协议 + 主题前缀"信任(永耀 MQTT 下发不带 token)
        if (auth_ && !sess.authed && topicTrusted(p, topic)) {
            sess.authed = true; sess.role = Permission::OPERATOR;
        }
        if (auth_ && !sess.authed) { ++unauthorizedDropped_; continue; }
        if (bus_) bus_->publish(m);                     // 4) 归一消息进总线 -> L2
    }
}
int PresentationLayer::report(const Message& m) {
    // 任务级上报目标优先: 永耀报告必须 POST 到命令里的 alarm_upload, 不能当 MQTT 消息发出去。
    if (!m.egressUrl.empty()) {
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
    // 无 URL: 按来源协议端点发送(通用告警/心跳)
    IEndpoint* ep = endpoints_.byProtocol(m.origin);
    if (!ep) ep = endpoints_.byProtocol(ProtocolId::MQTT);
    if (!ep) return -1;
    ByteBuffer out;
    IProtocolCodec* codec = codecs_.get(ep->protocol(), CodecDir::OUTBOUND);
    if (!codec || !codec->encode(m, out)) return -2;
    return ep->send(m.source, out);
}
// G-1 上报邮箱容量上限: 与"水位替代无限增长"硬规约一致, 满则丢最旧(告警上报允许极小概率丢旧值,
//   生产可改为落盘重试队列)。这里取一个足够宽松、又防失控的定值。
static constexpr std::size_t EGRESS_CAP = 1024;

void PresentationLayer::start() {
    endpoints_.startAll();
    // 起 T-Egress 上报消费线程: 总线直通只入队, 本线程负责编码 + send, 把网络 I/O 移出 L2 线程。
    if (!egressOn_.exchange(true)) {
        egressTh_ = std::thread(&PresentationLayer::egressLoop, this);
    }
}
void PresentationLayer::stop() {
    endpoints_.stopAll();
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
            m = std::move(egressQ_.front());
            egressQ_.pop_front();
        }
        report(m);
    }
}

void PresentationLayer::enqueueEgress(const Message& m) {
    {
        std::lock_guard<std::mutex> g(egressMtx_);
        if (egressQ_.size() >= EGRESS_CAP) {
            egressQ_.pop_front();                                  // 满则丢最旧(有界, 防失控增长)
            const std::size_t dropped = ++egressDropped_;
            logx::info("", "[egress] mailbox full (%zu), dropping oldest report (total dropped %zu)\n",
                        EGRESS_CAP, dropped);
        }
        egressQ_.push_back(m);                                      // 拷一份入队, 所有权交给消费者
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
            m = std::move(egressQ_.front());
            egressQ_.pop_front();
        }                                            // 出锁后再做慢操作(网络 send), 不阻塞生产者入队
        report(m);
    }
}

} // namespace iotbox
