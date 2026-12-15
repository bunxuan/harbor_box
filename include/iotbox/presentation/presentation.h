// presentation.h — L1 表示层(网络 + 表示合一)：只处理"对外信令协议"的统一管理与解析
//
// 信令协议：MQTT / HTTP / WebSocket / 私有TCP（媒体协议不在这里，见 driver.h 的虚拟设备）
// 职责链：开各类 Server & Client -> 字节流经 codec 解析归一成 Message -> 鉴权/会话 ->
//         经 IMessageBus 与 L2 交换。协议差异止步于此，L2 只认归一后的 Message。
//
// 引入成熟框架的位置(生产)：端点基于 Boost.Asio, 全部端点跑在同一 io_context；
//   MQTT/HTTP/WS 用对应库的 codec 实现替换下面 IProtocolCodec 的样例实现即可, 主干不动。
#ifndef IOTBOX_PRESENTATION_H
#define IOTBOX_PRESENTATION_H

#include <atomic>
#include <condition_variable>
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
#include "iotbox/core/runtime.h"

// libmosquitto 的 C 类型: 全局作用域前向声明, 公共头不引 mosquitto.h
struct mosquitto;
struct mosquitto_message;

namespace iotbox {

// ————————————————————————————————————————————————
//  可插拔协议编解码器：新增协议 = 加一个 codec, 不动主干(开闭原则)。
//  关键: feed() 负责处理 TCP 粘包/半包——把任意切分的字节攒成完整帧再交 decode()。
// ————————————————————————————————————————————————
class IProtocolCodec {
public:
    virtual ~IProtocolCodec() = default;
    virtual ProtocolId protocol() const = 0;
    virtual int  feed(const ByteBuffer& chunk) = 0;          // 投喂字节, 返回本次消费字节数
    virtual bool decode(Message& out) = 0;                   // 缓冲内若有完整帧 -> 归一消息(可能需多次调用)
    virtual bool encode(const Message&, ByteBuffer& out) = 0;// 消息 -> 待发送字节
};

// 行分帧 JSON 编解码器(演示样例)：一条消息 = 一行以 '\n' 结尾的 JSON。
//   真实里 MQTT/HTTP 各自实现, 但"feed 攒包 + decode 取整帧"的两段式接口一致。
class JsonLineCodec final : public IProtocolCodec {
public:
    explicit JsonLineCodec(ProtocolId p = ProtocolId::MQTT) : proto_(p) {}
    ProtocolId protocol() const override { return proto_; }
    int  feed(const ByteBuffer& chunk) override;
    bool decode(Message& out) override;
    bool encode(const Message&, ByteBuffer& out) override;
private:
    ProtocolId  proto_;
    std::string buf_;          // 粘包缓冲区: 存放"收到但尚不成帧"的半包字节
};

// codec 注册表: 按 (ProtocolId, 方向) 索引。
//   收/发分槽: 同一协议的上行编码与下行解码可以是不同实现(如永耀下行收 task_config、上行发 report)，
//   也避免"新增一个协议 codec 就把同协议通用 codec 顶掉"。
enum class CodecDir { INBOUND, OUTBOUND };

class CodecRegistry final {
public:
    // 兼容旧用法: 同一 codec 同时注册到收/发两侧
    void add(std::shared_ptr<IProtocolCodec> c) {
        addInbound(c);
        addOutbound(c);
    }
    void addInbound(std::shared_ptr<IProtocolCodec> c)  { in_[static_cast<int>(c->protocol())]  = std::move(c); }
    void addOutbound(std::shared_ptr<IProtocolCodec> c) { out_[static_cast<int>(c->protocol())] = std::move(c); }
    IProtocolCodec* get(ProtocolId p, CodecDir d = CodecDir::INBOUND) const {
        const auto& m = (d == CodecDir::INBOUND) ? in_ : out_;
        auto it = m.find(static_cast<int>(p));
        return it == m.end() ? nullptr : it->second.get();
    }
private:
    std::unordered_map<int, std::shared_ptr<IProtocolCodec>> in_;
    std::unordered_map<int, std::shared_ptr<IProtocolCodec>> out_;
};

// ————————————————————————————————————————————————
//  端点: 统一"服务端"与"客户端"。生产基于 Boost.Asio, demo 用可注入的收字节口模拟。
// ————————————————————————————————————————————————
class IEndpoint {
public:
    // 收包回调: 必须带上"原始主题 + retain"——MQTT 的主题是语义的一部分(Python 版靠 topic 订阅、
    // 靠 retain 过滤历史消息)，不能只用裸字节。
    using RecvCb = std::function<void(ConnId, const std::string& topic, const ByteBuffer&, bool retain)>;
    virtual ~IEndpoint() = default;
    virtual ProtocolId protocol() const = 0;
    virtual bool listen(const std::string& addr) = 0;                // 服务端: 监听
    virtual bool connect(const std::string& addr) = 0;               // 客户端: 主动连
    virtual void close() = 0;
    virtual int  send(ConnId, const ByteBuffer&) = 0;                // 向连接发字节
    virtual void onReceive(RecvCb cb) = 0;                           // 注册收包回调
    // 演示注入: 模拟"网络收到一段字节", 触发 onReceive(生产由 Asio 读完成回调触发)
    void simulateInbound(ConnId c, const ByteBuffer& b) {
        if (recv_) recv_(c, std::string(), b, false);
    }
protected:
    RecvCb recv_;
};

// 四种信令端点。demo 内部行为一致(委托 recv_), 差异留给真实协议实现填充。
class TcpEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::PRIVATE_TCP; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
class HttpEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::HTTP; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
class WebSocketEndpoint final : public IEndpoint {
public:
    ProtocolId protocol() const override { return ProtocolId::WEBSOCKET; }
    bool listen(const std::string&) override { return true; }
    bool connect(const std::string&) override { return true; }
    void close() override {}
    int  send(ConnId, const ByteBuffer&) override { return 0; }
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }
};
// MQTT 端点: 客户端语义(盒子主动连 broker)。
//   编了 libmosquitto(IOTBOX_WITH_MQTT=ON) 且 configure() 给了 host 时, connect() 才是真连接:
//   库线程收包 -> onMessage -> deliver() -> L1 流水线。否则保持空壳(不发包, 只计数), 便于单测。
class MqttEndpoint final : public IEndpoint {
public:
    MqttEndpoint();
    ~MqttEndpoint() override;

    ProtocolId protocol() const override { return ProtocolId::MQTT; }
    bool listen(const std::string& addr) override { (void)addr; return false; }  // 只做客户端: 恒 false, 让 startAll 走 connect
    bool connect(const std::string& addr) override;    // addr 为空时用 configure() 配的 host:port
    void close() override;
    int  send(ConnId, const ByteBuffer&) override;     // 平台不上行走 MQTT; 保留计数, 真发留空
    void onReceive(RecvCb cb) override { recv_ = std::move(cb); }

    // 装配期配置: config.json 的 mqtt_ip/mqtt_port/mqtt_username/mqtt_password/mqtt_topic/sip
    void configure(const std::string& host, int port,
                   const std::string& clientId,
                   const std::string& username, const std::string& password,
                   const std::string& topic, int qos);

    // —— 订阅与前置过滤：等价 Python 版 client.subscribe(topic) + if not msg.retain ——
    void subscribeTopic(const std::string& t);
    bool accepts(const std::string& topic) const;
    // 真实库回调走这里(而不是 simulateInbound)：先过滤 retain/topic, 再进 L1 流水线
    bool deliver(ConnId c, const std::string& topic, const ByteBuffer& b, bool retain);

    bool enabled()   const;              // 配了 mqtt_ip 且编了库
    bool connected() const;
    std::size_t sentCount()        const;
    std::size_t retainedDropped()  const;
    std::size_t topicDropped()     const;
    std::size_t receivedCount()    const;
private:
    struct Impl;                          // 库句柄/线程/状态藏在 cpp, 公共头不引 mosquitto.h
    static void onConnectCb(::mosquitto* mos, void* obj, int rc);
    static void onDisconnectCb(::mosquitto* mos, void* obj, int rc);
    static void onMessageCb(::mosquitto* mos, void* obj, const ::mosquitto_message* msg);
    std::unique_ptr<Impl> impl_;
};

// 端点总管: 装配期登记全部 Server/Client, 统一启停(你说的"开启各协议 Server/Client 并统一管理")
class EndpointManager final {
public:
    void add(std::shared_ptr<IEndpoint> e) { list_.push_back(std::move(e)); }
    void startAll();                                 // 按配置批量起 Server/Client
    void stopAll();
    IEndpoint* byProtocol(ProtocolId p);             // 供上报时按协议选出口
    auto& endpoints() { return list_; }
private:
    std::vector<std::shared_ptr<IEndpoint>> list_;
};

// ————————————————————————————————————————————————
//  会话与鉴权
// ————————————————————————————————————————————————
struct Session {
    ConnId        conn = 0;                    // 归属连接
    bool          authed = false;              // 是否已鉴权
    Permission    role = Permission::NONE;     // 鉴权后的角色(RBAC)
    std::vector<std::string> subscriptions;    // 已订阅主题(MQTT 语义)
    std::int64_t  lastHeartbeat = 0;           // 最近心跳时刻, 供过期清理
};
class ISessionManager {
public:
    virtual ~ISessionManager() = default;
    virtual Session& create(ConnId) = 0;
    virtual Session* get(ConnId) = 0;
    virtual void drop(ConnId) = 0;
    virtual void sweepExpired(std::int64_t now, std::int64_t ttlMs) = 0;  // 清理超时未心跳会话
};
class SessionManager final : public ISessionManager {
public:
    Session& create(ConnId c) override { return sessions_[c]; }
    Session* get(ConnId c) override { auto it = sessions_.find(c); return it==sessions_.end()?nullptr:&it->second; }
    void drop(ConnId c) override { sessions_.erase(c); }
    void sweepExpired(std::int64_t now, std::int64_t ttlMs) override;
    std::size_t count() const { return sessions_.size(); }
private:
    std::mutex mtx_;                                     // 会话表跨连接线程访问, 需加锁
    std::unordered_map<ConnId, Session> sessions_;
};

class IAuthService {
public:
    virtual ~IAuthService() = default;
    virtual bool checkDeviceToken(const Message&) = 0;               // 设备侧: 白名单 + 时间戳签名
    virtual bool checkJwt(const std::string& token, Permission& outRole) = 0;  // 人/平台侧
    // 连接级信任(平台长连接，如永耀 MQTT 天然不带 token)；默认不信任
    virtual bool checkConnection(ConnId) const { return false; }
};
// 演示鉴权: 设备/连接白名单 + 极简"jwt"(角色:权限 字符串)。生产换 libjwt/国密。
class AuthService final : public IAuthService {
public:
    void allowDevice(DeviceId id)     { deviceWhitelist_.insert(id); }
    void allowConnection(ConnId cid)  { connWhitelist_.insert(cid); }   // 平台固定链路(永耀 MQTT 无 token)
    bool checkDeviceToken(const Message& m) override;
    bool checkConnection(ConnId cid) const { return connWhitelist_.count(cid) != 0; }
    bool checkJwt(const std::string& token, Permission& outRole) override;
private:
    std::set<DeviceId> deviceWhitelist_;   // 允许接入的设备白名单
    std::set<ConnId>   connWhitelist_;     // 允许直接接入的连接白名单(平台长连接)
};

// ————————————————————————————————————————————————
//  出站 HTTP 客户端：永耀报告是 POST 到任务里的 alarm_upload，不是 MQTT publish。
//  生产实现换 libcurl/Boost.Beast + mTLS；demo/测试用 RecordingHttpClient 记录每次 POST。
// ————————————————————————————————————————————————
class IHttpClient {
public:
    virtual ~IHttpClient() = default;
    // 返回 HTTP 状态码；0 表示未发出/失败。body 为已编码好的 JSON 文本。
    virtual int post(const std::string& url, const std::string& token, const std::string& body) = 0;
};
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

// 生产桥接：调用系统 curl（HTTPS 用 -k 兼容现场自签证书）。
// 只负责把已编码好的 JSON POST 出去并返回 HTTP 状态码；与 Python 的 requests.post 等价。
class CurlCliHttpClient final : public IHttpClient {
public:
    explicit CurlCliHttpClient(int timeoutSec = 10) : timeoutSec_(timeoutSec) {}
    int post(const std::string& url, const std::string& token, const std::string& body) override;
private:
    int timeoutSec_ = 10;
};

// ————————————————————————————————————————————————
//  预置位图片上传：抓到图就传一张（multipart/form-data）。
//  两个接口字段不同，用 kind 区分：
//    INSPECTION  /api/detection/inspection/upload —— 只要图 + 通道 + 预置位（图片归档）
//    SILENT      /api/detection/silent/upload     —— 还要 result_text(服务端校验非空)
//  与报告不同路：报告是"判定结论"走 alarm_upload，这里是"图 + 点位"入库。
//  失败只记日志，不影响本次巡检的判定与报告。
// ————————————————————————————————————————————————
enum class ImageUploadKind { INSPECTION, SILENT };

struct ImageUploadRequest {
    const std::uint8_t* jpeg = nullptr;     // 整帧 JPEG 原始字节
    std::size_t         len  = 0;
    std::string         channel;            // 通道号
    int                 presetSn = 0;       // 设备预置位号(>0)
    std::string         captureTime;        // "YYYY-MM-DD HH:MM:SS"，空则由服务端取
    std::string         url;                // 完整地址；空 = 没有出口，直接返回 0
    ImageUploadKind     kind = ImageUploadKind::INSPECTION;
    std::string         resultText;         // SILENT 必填：服务端不接受空串
    double              confidence = 0.0;   // SILENT 可选
};

class IImageUploader {
public:
    virtual ~IImageUploader() = default;
    // 返回 HTTP 状态码，0 = 未发出/失败。
    virtual int upload(const ImageUploadRequest& req) = 0;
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
//
//  只有一条投递路径: publish 遍历订阅表快照、逐个调回调。
//    "直通 / 换线程"是**订阅时**的选择, 不是总线运行期判断:
//      传 Handler       -> 就在发布者线程里跑(适合置位、记账这类微秒级动作)
//      传 QueueHandle   -> 内部包成"tryPush 进队列"的回调, 由对方线程处理
//  两种用法共享同一份数据结构, publish 里没有任何分支。
//
//  并发: COW 快照(订阅只在装配期发生, publish 高频且完全无锁) +
//        每线程重入深度上限(防 handler 里再 publish 同一 topic 递归爆栈)。
// ————————————————————————————————————————————————
class IMessageBus {
public:
    using Handler = std::function<void(const Message&)>;
    virtual ~IMessageBus() = default;
    // 直通订阅: 回调在发布者线程执行
    virtual void subscribe(const std::string& topic, Handler h) = 0;
    // 队列订阅: 消息拷一份进对方队列, 由对方 Lane 的线程处理(隔离/背压)
    virtual void subscribe(const std::string& topic, QueueHandle<Message> q) = 0;
    virtual void publish(const Message& m) = 0;
};

class MessageBus final : public IMessageBus {
public:
    void subscribe(const std::string& topic, Handler h) override;
    void subscribe(const std::string& topic, QueueHandle<Message> q) override;
    void publish(const Message& m) override;
    std::size_t subscriberCount(const std::string& topic) const;
private:
    // 订阅项只有一种形态: 回调。队列订阅在 subscribe 时就地包成"tryPush 进队列"回调。
    using Subs = std::shared_ptr<const std::vector<Handler>>;   // 不可变订阅表快照(COW)

    Subs snapshot(const std::string& topic) const;          // 无锁读: 拿当前 shared_ptr 快照
    mutable std::mutex      mapMtx_;                        // 仅写(增订阅)时加锁; 读走快照不阻塞
    std::unordered_map<std::string, Subs> table_;           // topic -> 订阅表(COW 换指针)
    // BLK-1: 重入深度是"每线程栈"的概念, 绝不能用跨线程共享计数(高并发下会被无关线程顶高 -> 随机丢消息)。
    //   改为在 publish() 内用 thread_local 计数器, 故这里不再持有 depth_ 成员; MAXR 仍是每线程上限。
    static constexpr int    MAXR = 8;                       // 允许的最大重入层数(每线程)
};

// ————————————————————————————————————————————————
//  表示层门面: 装配端点/codec/会话/鉴权/总线, 管理生命周期, 并串起收包->解析->鉴权->发布。
// ————————————————————————————————————————————————
class PresentationLayer final {
public:
    void init(const JsonPtr& config, IMessageBus* bus, IAuthService* auth);  // 注册codec+建端点+绑bus
    void start();                                                            // 起 T1 网络I/O + T2 解析/路由 + T-Egress 上报线程
    void stop();
    // 演示: 从某协议端点注入一段原始字节(无主题), 走 codec.feed->decode->鉴权->publish
    void injectInbound(ProtocolId p, ConnId c, const ByteBuffer& raw);
    // 真实端点路径: 带原始主题 + retain
    void injectInbound(ProtocolId p, ConnId c, const std::string& topic,
                       const ByteBuffer& raw, bool retain = false);

    // 平台链路信任: 该协议下 topic 前缀匹配的消息免 JWT(永耀 MQTT 下发无 token)
    void trustInbound(ProtocolId p, const std::string& topicPrefix);
    // 注入 HTTP 出站实现(生产 libcurl；测试 RecordingHttpClient)
    void setHttpClient(IHttpClient* c) { http_ = c; }
    void setReportToken(const std::string& t) { reportToken_ = t; }

    // 上报出口: 有 egressUrl 走 HTTP POST；否则按来源协议端点发送(告警/心跳)
    int  report(const Message& m);
    // G-1: 异步上报入队。总线直通订阅回调在"发布者(编排 actor)线程"上只把消息拷进邮箱即刻返回,
    //   真正的编码 + 网络 send 由本层 egress 线程完成 —— 网络 I/O 不再占用/阻塞巡检状态机线程。
    void enqueueEgress(const Message& m);
    CodecRegistry&   codecs()   { return codecs_; }
    EndpointManager& endpoints(){ return endpoints_; }

    // 观测: 被前置丢弃的消息分类计数
    std::size_t retainedDropped()   const { return retainedDropped_; }
    std::size_t unauthorizedDropped() const { return unauthorizedDropped_; }
    std::size_t egressDropped()     const { return egressDropped_; }   // 上报邮箱满丢最旧计数
private:
    void wireEndpoint(const std::shared_ptr<IEndpoint>& e);   // 把端点收包接到本层解析流水线
    void egressLoop();                                         // egress 线程体: 弹邮箱 -> report
    bool topicTrusted(ProtocolId p, const std::string& topic) const;

    CodecRegistry     codecs_;
    EndpointManager   endpoints_;
    SessionManager    sessions_;
    IMessageBus*      bus_ = nullptr;   // 到 L2 的唯一通道(不拥有)
    IAuthService*     auth_ = nullptr;  // 鉴权服务(不拥有)
    IHttpClient*      http_ = nullptr;  // HTTP 出站(不拥有；空则回落到端点发送)
    std::string       reportToken_;     // 默认上报 token(任务级 token 优先)
    std::vector<std::pair<ProtocolId, std::string>> trusted_;   // 免鉴权主题前缀
    std::atomic<std::size_t> retainedDropped_{0};
    std::atomic<std::size_t> unauthorizedDropped_{0};

    // G-1 上报邮箱: 生产者=总线直通(任意线程), 消费者=egress 线程, 用互斥+条件变量解耦。
    std::mutex              egressMtx_;
    std::condition_variable egressCv_;
    std::deque<Message>     egressQ_;
    std::atomic<bool>       egressOn_{false};
    std::atomic<std::size_t> egressDropped_{0};   // 邮箱满丢弃(最旧)总计, 供观测
    std::thread             egressTh_;   // 专用上报线程(T-Egress)
};

} // namespace iotbox

#endif // IOTBOX_PRESENTATION_H
