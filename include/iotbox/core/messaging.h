// messaging.h — L2 业务层需要的"投递能力"契约（不含任何端点/会话/codec 细节）
//
// 放在 core 而不是 presentation：业务层要的只是"把一条归一 Message 发出去 / 订阅某个 topic"，
//   与协议端点怎么实现无关。presentation 反向实现它，业务头文件因此不再依赖 presentation.h。
//
// 谁定义什么：
//   core/messaging.h   接口 IMessageBus（本文件）
//   core/common.h      数据 Message / Payload / MsgType / ProtocolId
//   presentation/*     实现 MessageBus、端点、codec、会话、鉴权
//
// 换传输机制（MQTT -> 内部队列 / 共享内存 / IPC）时，只要新实现满足这三个方法，
//   业务层与 L2 的 class 声明一行都不用改。
#ifndef IOTBOX_CORE_MESSAGING_H
#define IOTBOX_CORE_MESSAGING_H

#include <functional>
#include <string>

#include "iotbox/core/common.h"   // Message
#include "iotbox/core/queues.h"   // QueueHandle<Message>

namespace iotbox {

class IMessageBus {
public:
    using Handler = std::function<void(const Message&)>;
    virtual ~IMessageBus() = default;
    // 直通订阅: 回调在发布者线程执行
    virtual void subscribe(const std::string& topic, Handler h) = 0;
    // 队列订阅: 消息拷一份进对方队列, 由对方线程处理(隔离/背压)
    virtual void subscribe(const std::string& topic, QueueHandle<Message> q) = 0;
    virtual void publish(const Message& m) = 0;
};

}  // namespace iotbox

#endif  // IOTBOX_CORE_MESSAGING_H