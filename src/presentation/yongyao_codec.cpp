// yongyao_codec.cpp — 永耀协议编解码实现：下行命令归一 / 上行报告编码
#include "iotbox/presentation/yongyao_codec.h"

#include <cctype>

namespace iotbox {

// 标量取值：task_name 等字段永耀侧可能发数字(54)也可能发字符串，统一收敛为字符串
static std::string scalar(const Json& v) {
    switch (v.type()) {
        case Json::Type::STRING: return v.asString("");
        case Json::Type::NUMBER: return std::to_string(v.asInt());
        default:                 return v.asString("");
    }
}
// 数字/字符串统一取整数(preset_id 协议文档写 String, 真实样例是 Number, 两边都要吃)
static int scalarInt(const Json& v, int def = 0) {
    switch (v.type()) {
        case Json::Type::NUMBER: return static_cast<int>(v.asInt());
        case Json::Type::STRING:
            try { return std::stoi(v.asString("")); } catch (...) { return def; }
        default: return def;
    }
}

// 一个 algo 名归一：去首尾空白 + 全部转小写（对照表只存小写）
static std::string normAlgo(std::string s) {
    std::size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    std::string out;
    out.reserve(e - b);
    for (std::size_t i = b; i < e; ++i)
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(s[i]))));
    return out;
}

// "a,b;c" -> ["a","b","c"]；空段丢弃
static void splitAppend(const std::string& s, Json& arr) {
    std::size_t start = 0;
    while (start <= s.size()) {
        const std::size_t p = s.find_first_of(",;", start);
        const std::string piece = s.substr(start, p == std::string::npos ? std::string::npos : p - start);
        const std::string name = normAlgo(piece);
        if (!name.empty()) arr.push_back(Json(name));
        if (p == std::string::npos) break;
        start = p + 1;
    }
}

// algo 字段四种形态都要吃: "a,b" / ["a","b"] / null / 缺失
// 入参取非 const 引用: Json 的数组下标只有非 const 版
static Json parseAlgos(Json& v) {
    Json arr = Json::array();
    if (v.isArray()) {
        for (std::size_t i = 0; i < v.size(); ++i) {
            const std::string name = normAlgo(v[i].asString(""));
            if (!name.empty()) arr.push_back(Json(name));
        }
    } else if (v.type() == Json::Type::STRING) {
        splitAppend(v.asString(""), arr);
    }
    return arr;
}

// ==================================================================
//  分帧：字符串转义感知的大括号配平。
//  start 必须指向 '{'；返回配平 '}' 的下标，未配平(半包)返回 npos。
// ==================================================================
static std::size_t balancedEnd(const std::string& s, std::size_t start) {
    int  depth = 0;
    bool inStr = false, esc = false;
    for (std::size_t i = start; i < s.size(); ++i) {
        const char ch = s[i];
        if (inStr) {                                   // 字符串内部只跟踪转义与收引号
            if (esc)                 esc = false;
            else if (ch == '\\')     esc = true;
            else if (ch == '"')      inStr = false;
            continue;
        }
        if (ch == '"')      inStr = true;              // 进入字符串(嵌套 JSON 文本不会被误配平)
        else if (ch == '{') ++depth;
        else if (ch == '}') { if (--depth == 0) return i; }
    }
    return std::string::npos;
}

int YongYaoCodec::feed(const ByteBuffer& chunk) {
    // MQTT 单条 pub 本是完整 payload, 但注入/网络层可能任意切分, 统一攒进缓冲。
    // 上限: 单条 365 预置位命令约 20KB; 1MB 足够且能挡住异常报文把内存撑爆。
    static constexpr std::size_t kMaxFrame = 1024u * 1024u;
    if (chunk.data.size() > kMaxFrame) {                 // 超限报文整条丢弃
        buf_.clear();
        ++overflowDropped_;
        return static_cast<int>(chunk.data.size());
    }
    buf_.append(reinterpret_cast<const char*>(chunk.data.data()), chunk.data.size());
    if (buf_.size() > kMaxFrame) {                       // 半包累积超限: 丢掉最旧, 防无限增长
        buf_.erase(0, buf_.size() - kMaxFrame);
        ++overflowDropped_;
    }
    return static_cast<int>(chunk.data.size());
}

bool YongYaoCodec::decode(Message& out) {
    for (;;) {                                    // 坏帧循环丢弃, 不用递归(连续坏帧会爆栈)
        // 定位下一个对象的起点, 丢弃其前的空白/杂质
        const std::size_t begin = buf_.find('{');
        if (begin == std::string::npos) {
            if (buf_.find_last_not_of(" \t\r\n") == std::string::npos) buf_.clear();  // 纯空白: 清防膨胀
            return false;
        }
        if (begin > 0) buf_.erase(0, begin);

        const std::size_t end = balancedEnd(buf_, 0);
        if (end == std::string::npos) return false;    // 半包: 留在缓冲里等下一次 feed

        const std::string doc = buf_.substr(0, end + 1);
        buf_.erase(0, end + 1);                        // 消费掉这一帧

        JsonPtr root = Json::parse(doc);
        if (!root || !root->isObject()) { ++badFrameDropped_; continue; }  // 坏帧: 丢弃取下一帧
        Json& j = *root;                               // Json 数组下标只有非 const 版, 统一用非 const 引用

    out = Message{};
    out.type   = MsgType::COMMAND;
    out.origin = proto_;
    const std::string ev = j.at("event").asString("");

    // —— 巡检任务下发/停止: 归一成 L2 认识的任务树 ——
    if (ev == "/polling_task_config" || ev == "/polling_task_stop") {
        out.payload.topic = (ev == "/polling_task_config") ? TOPIC_CMD_INSPECTION
                                                           : TOPIC_CMD_INSPECTION_STOP;
        Json n = Json::object();
        n["event"]      = Json(ev);
        n["message_id"] = Json(scalar(j.at("message_id")));   // 数字型 message_id 也要收敛

        Json& tc = j["task_config"];               // 存在即取数组, 缺失则升格为对象(isArray 判掉)
        Json tasks = normalizeTasks(tc);
        n["task_count"] = Json(static_cast<std::int64_t>(tasks.size()));
        n["tasks"]      = tasks;
        out.payload.json = makeJson(std::move(n));
        return true;
    }

    // —— 采集类: /snapshot_task_config(图片归档) 与 /silent_task_config(静默检测) ——
    //   两者报文同形, 差别只在运行期走哪个上传接口(/silent/upload 多一个 result_text)。
    //   这里只归字段, 不判定、不查标定。
    if (ev == "/snapshot_task_config" || ev == "/silent_task_config") {
        const bool silent = (ev == "/silent_task_config");
        out.payload.topic = silent ? TOPIC_CMD_SILENT : TOPIC_CMD_SNAPSHOT;
        Json n = Json::object();
        n["event"]      = Json(ev);
        n["message_id"] = Json(scalar(j.at("message_id")));
        Json& tc = j["task_config"];
        Json tasks = normalizeSnapshotTasks(tc);
        n["task_count"] = Json(static_cast<std::int64_t>(tasks.size()));
        n["tasks"]      = tasks;
        out.payload.json = makeJson(std::move(n));
        return true;
    }

        // —— 未知事件: 透传给 L2 观察(统计/打印), 不静默丢弃 ——
        out.type          = MsgType::EVENT;
        out.payload.topic = TOPIC_EVT_YONGYAO;
        out.payload.json  = root;
        return true;
    }   // for(;;)
}

// —— task_config[] -> tasks[]：蛇形字段 -> 框架驼峰，algo 串 -> algos[] ——
//   点表不在这里: 报文只给"预置位 + 算法"，具体点位由 route 从标定展开。
Json YongYaoCodec::normalizeTasks(Json& taskConfig) {
    Json tasks = Json::array();
    Json& tc = taskConfig;
    if (!tc.isArray()) return tasks;              // 缺失/非数组 -> 空任务表
    for (std::size_t i = 0; i < tc.size(); ++i) {
        Json& t = tc[i];                          // 一条子任务 = 一个设备通道 + 一组算法
        const std::string upload  = t.at("alarm_upload").asString("");
        const std::string channel = t.at("camera_channel").asString("");
        if (upload.empty() || channel.empty()) {  // 缺上报地址/通道 -> 该条任务不可执行, 拒收
            ++rejectedTasks_;
            continue;
        }
        Json task = Json::object();
        task["taskName"]      = Json(scalar(t.at("task_name")));
        task["alarmUpload"]   = Json(upload);
        task["cameraSipId"]   = Json(t.at("camera_sip_id").asString(""));
        task["cameraChannel"] = Json(channel);
        Json algo = t.at("algo");                 // 取副本: Json 数组下标只有非 const 版
        task["algos"]         = parseAlgos(algo); // ["bmwh","jsxs"]

        Json presets = Json::array();
        Json& pa = t["preset_algo"];
        if (pa.isArray()) {
            for (std::size_t k = 0; k < pa.size(); ++k) {
                Json& src = pa[k];                // 预置位
                Json p = Json::object();
                p["presetId"]    = Json(scalarInt(src.at("preset_id")));   // 整数: 转台就用它
                p["presetBusId"] = Json(scalar(src.at("preset_bus_id")));  // null -> "": 历史字段
                p["presetName"]  = Json(src.at("preset_name").asString(""));
                presets.push_back(p);
            }
        }
        task["presetCount"] = Json(static_cast<std::int64_t>(presets.size()));
        task["presets"]     = presets;
        tasks.push_back(task);
    }
    return tasks;
}

// —— task_config[] -> tasks[]：采集任务的归一（字段比巡检少得多） ——
//   没有 algo / alarm_upload / preset_bus_id：这条线的产物是"图 + 通道 + 预置位号"。
//   upload_url 缺失时保留空串，运行期回落到 config.json 的 snapshot_upload_url。
Json YongYaoCodec::normalizeSnapshotTasks(Json& taskConfig) {
    Json tasks = Json::array();
    Json& tc = taskConfig;
    if (!tc.isArray()) return tasks;
    for (std::size_t i = 0; i < tc.size(); ++i) {
        Json& t = tc[i];
        const std::string channel = t.at("camera_channel").asString("");
        if (channel.empty()) {                    // 没有通道号就不知道传给谁，整条拒收
            ++rejectedTasks_;
            continue;
        }
        Json task = Json::object();
        task["taskName"]      = Json(scalar(t.at("task_name")));
        task["cameraSipId"]   = Json(t.at("camera_sip_id").asString(""));
        task["cameraChannel"] = Json(channel);
        task["uploadUrl"]     = Json(t.at("upload_url").asString(""));
        task["resultText"]    = Json(t.at("result_text").asString(""));  // 仅静默检测用

        Json presets = Json::array();
        Json& pl = t["preset_list"];
        if (pl.isArray()) {
            for (std::size_t k = 0; k < pl.size(); ++k) {
                Json& src = pl[k];
                Json p = Json::object();
                p["presetId"]   = Json(scalarInt(src.at("preset_id")));
                p["presetName"] = Json(src.at("preset_name").asString(""));
                presets.push_back(p);
            }
        }
        task["presetCount"] = Json(static_cast<std::int64_t>(presets.size()));
        task["presets"]     = presets;
        tasks.push_back(task);
    }
    return tasks;
}

bool YongYaoCodec::encode(const Message& m, ByteBuffer& out) {
    // —— 兜底: 非巡检报告的上行走通用 JSON 形态(与 JsonLineCodec 一致) ——
    if (m.payload.topic != TOPIC_EVT_REPORT || !m.payload.json) {
        Json o = Json::object();
        o["topic"] = Json(m.payload.topic);
        if (m.payload.json) o["body"] = *m.payload.json;
        o["ts"] = Json(static_cast<std::int64_t>(m.timestamp));
        const std::string s = o.dump();
        out.data.assign(s.begin(), s.end());
        return true;
    }

    // —— 巡检报告: 原样透传(snake_case) ——
    // 权威依据 = 现役生产版 C:\JyB\pwo\inspection\smart_inspect_new.py assemble_report:
    //   POST body 即 {task_name, camera_sip_id, camera_channel, current_preset{...},
    //                 event_type, preset_task_success/failed, preset_total, message,
    //                 result[{alarm_time_stamp, image, alarm_item[{alarm_type,alarm_value,alarm_desc}]}]}
    // assembleYyReport 产出的就是这个形状, 直接序列化发出 —— 与现役实现字节级一致。
    // (注意: harbor_box/py 下其他工程的协议文档与本产品无关, 不得作为本协议依据)
    const std::string s = m.payload.json->dump();
    out.data.assign(s.begin(), s.end());
    return true;
}

} // namespace iotbox
