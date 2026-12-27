// inspection_judge.cpp — 巡检判定器实现：Python process_result 判定逻辑的 C++ 移植
#include "iotbox/business/inspection_judge.h"

#include <cmath>
#include <cstdio>

namespace iotbox {

// ==================================================================
//  读数映射：Python convert_read_result 全量移植
// ==================================================================
std::string InspectionJudge::convertReadResult(const std::string& tag, float angle, float range) {
    if (tag == "KaiGuanT")   return "开关上";
    if (tag == "KaiGuanB")   return "开关下";
    if (tag == "KaiGuanL")   return "开关左";
    if (tag == "KaiGuanR")   return "开关右";
    if (tag == "KaiGuanTL")  return "开关左上";
    if (tag == "KaiGuanTR")  return "开关右上";
    if (tag == "KaiGuanBL")  return "开关左下";
    if (tag == "KaiGuanBR")  return "开关右下";
    if (tag == "XuanNiuT")   return "旋钮上";
    if (tag == "XuanNiuB")   return "旋钮下";
    if (tag == "XuanNiuL")   return "旋钮左";
    if (tag == "XuanNiuR")   return "旋钮右";
    if (tag == "XuanNiuTL")  return "旋钮左上";
    if (tag == "XuanNiuTR")  return "旋钮右上";
    if (tag == "XuanNiuBL")  return "旋钮左下";
    if (tag == "XuanNiuBR")  return "旋钮右下";
    if (tag == "KaiGuanGro") return "开关接地";
    if (tag == "KaiGuanClo") return "开关接通";
    if (tag == "KaiGuanErr") return "开关异常";
    if (tag == "KaiGuanON")  return "开关开";
    if (tag == "KaiGuanOFF") return "开关关";
    if (tag == "DengON")     return "灯亮";
    if (tag == "DengOFF")    return "灯灭";
    if (tag == "YaBanON")    return "压板合";
    if (tag == "YaBanOFF")   return "压板分";
    if (tag == "BaShouON")   return "把手开";
    if (tag == "BaShouOFF")  return "把手关";
    if (tag == "TRIPI")      return "TRIP通";
    if (tag == "TRIPO")      return "TRIP断";
    if (tag == "TRIPE")      return "TRIP异常";
    if (tag == "YiBiao") {
        float a = angle;
        if (a < 15.f) a = 0.f;                       // 死区：角度过小视为零位（同 Python）
        char buf[64];
        std::snprintf(buf, sizeof(buf), "指针值: %.2f", (a / 90.f) * range);
        return buf;
    }
    return tag;                                      // 未映射类别原样返回（同 Python）
}

std::string InspectionJudge::convertReadResultDesc(const std::string& tag, float angle, float range,
                                                   const std::string& replaceText) {
    if (!replaceText.empty()) {
        // 格式 "tag1:文本1;tag2:文本2"：取第一个"包含 tag"的条目冒号后的文本（同 Python 语义）
        std::size_t start = 0;
        while (start <= replaceText.size()) {
            const std::size_t semi = replaceText.find(';', start);
            const std::string item = replaceText.substr(
                start, semi == std::string::npos ? std::string::npos : semi - start);
            const std::size_t colon = item.find(':');
            if (colon != std::string::npos && item.compare(0, colon, tag) == 0)
                return item.substr(colon + 1);
            if (semi == std::string::npos) break;
            start = semi + 1;
        }
    }
    return convertReadResult(tag, angle, range);
}

const char* InspectionJudge::alarmTypeOf(int type) {
    switch (type) {
        case 1:  return "MeterPointerValue";   // 仪表读数（新协议里也叫 MeterReading）
        case 2:  return "SwitchValue";         // 开关状态
        case 3:  return "ButtonLightStatus";   // 按钮/指示灯
        case 4:  return "DoorOpen";            // 箱门打开
        case 5:  return "GlassBroken";         // 门窗破碎
        case 6:  return "OilLeakage";          // 渗漏油
        case 7:  return "MetalCorrosion";      // 金属锈蚀
        case 8:  return "SurfaceOilStain";     // 部件表面油污
        case 9:  return "InsulatorBreakage";   // 绝缘子破裂
        default: return "";
    }
}

// 缺陷类(6..9)的中文文案；1..5 的文案在 convertReadResult 里按类别给，不走这里
static const char* defectNameOf(int type) {
    switch (type) {
        case 6:  return "渗漏油";
        case 7:  return "金属锈蚀";
        case 8:  return "部件表面油污";
        case 9:  return "绝缘子破裂";
        default: return "";
    }
}

// —— algo 名 → 标定 type 位掩码 ——
// 一张表涵盖三种写法: 新英文名 / 旧英文名 / 旧拼音缩写。平台侧改名只改这里。
// 注意 kybzt 暂按"绝缘子破裂"理解, 待平台确认后修正即可(不影响其它名字)。
struct AlgoEntry { const char* name; int type; };
static const AlgoEntry kAlgoTable[] = {
    {"meterreading",        1},
    {"meterpointervalue",   1},   // 旧名
    {"switchvalue",         2},
    {"buttonlightstatus",   3},
    {"dooropen",            4},
    {"glassbroken",         5},
    {"oilleakage",          6},
    {"metalcorrosion",      7},
    {"jsxs",                7},   // 金属锈蚀(拼音缩写)
    {"surfaceoilstain",     8},
    {"bmwh",                8},   // 表面污秽/油污(拼音缩写)
    {"insulatorbreakage",   9},
    {"kybzt",               9},   // 待确认
};

unsigned InspectionJudge::algoTypeMask(const std::string& algo) {
    if (algo.empty()) return 0;
    // 截图不查标定: 单独一位, 由 route 展开成"截图点", 抓完图直接上报, 不进推理。
    if (algo == "snapshot") return kAlgoSnapshot;
    if (algo == "all")      return kAlgoAll;                    // 全类型都判(调试用)
    for (const auto& e : kAlgoTable)
        if (algo == e.name) return 1u << e.type;
    return 0;
}

std::string InspectionJudge::algoNameOfType(int type) {
    switch (type) {
        case 1: return "meterreading";
        case 2: return "switchvalue";
        case 3: return "buttonlightstatus";
        case 4: return "dooropen";
        case 5: return "glassbroken";
        case 6: return "oilleakage";
        case 7: return "metalcorrosion";
        case 8: return "surfaceoilstain";
        case 9: return "insulatorbreakage";
        default: return std::string();
    }
}

std::string InspectionJudge::maskToString(unsigned mask) {
    if (mask == kAlgoAll) return "all";
    std::string s;
    if (mask & kAlgoSnapshot) s = "snapshot";
    for (int t = 1; t <= 31; ++t) {
        if (t == 30) continue;                                  // bit30 是截图位, 不是 type
        if (!(mask & (1u << t))) continue;
        if (!s.empty()) s += ",";
        s += alarmTypeOf(t);
    }
    return s.empty() ? "none" : s;
}

float InspectionJudge::centerDist(float sx1, float sy1, float sx2, float sy2,
                                  float tx1, float ty1, float tx2, float ty2) {
    const float dx = (sx1 + sx2) / 2.f - (tx1 + tx2) / 2.f;
    const float dy = (sy1 + sy2) / 2.f - (ty1 + ty2) / 2.f;
    return std::sqrt(dx * dx + dy * dy);
}

// ==================================================================
//  判定主体：Python process_result 的类型分支移植
// ==================================================================
YyJudgeResult InspectionJudge::judge(const std::vector<YyRecognition>& recognitions,
                                     const YyCalibration& cal,
                                     float offsetX, float offsetY) const {
    YyJudgeResult r;
    r.alarmType = alarmTypeOf(cal.type);

    // —— type 4 箱门：box_open 直判 ——
    if (cal.type == 4) {
        bool open = false;
        for (const auto& rec : recognitions)
            if (rec.cls == "box_open") {
                open = true;
                r.detected = true;
                r.confidence = rec.score;
                r.hasBox = true;
                r.bx1 = rec.x1; r.by1 = rec.y1; r.bx2 = rec.x2; r.by2 = rec.y2;
                break;
            }
        r.matched    = true;                            // 直判类总能给出结论
        r.alarmValue = open ? "检测到箱门打开" : "未检测到箱门打开";
        r.alarmDesc  = r.alarmValue;
        return r;
    }

    // —— type 5 门窗：broken 直判 ——
    //   Python 版此处误写 has_door_open，导致永远输出"未检测到"——已修复（bug #1）
    if (cal.type == 5) {
        bool broken = false;
        for (const auto& rec : recognitions)
            if (rec.cls == "broken") {
                broken = true;
                r.detected = true;
                r.confidence = rec.score;
                r.hasBox = true;
                r.bx1 = rec.x1; r.by1 = rec.y1; r.bx2 = rec.x2; r.by2 = rec.y2;
                break;
            }
        r.matched    = true;
        r.alarmValue = broken ? "检测到门窗破碎" : "未检测到门窗破碎";
        r.alarmDesc  = r.alarmValue;
        return r;
    }

    // —— type 6..9 缺陷类：按"有无同名类别检出"直判 ——
    //   模型侧把类别名起成 alarm_type 同名(如 "MetalCorrosion")即可直接命中；
    //   没有对应模型时识别结果为空, 判为"未检测到", 不误报。
    if (cal.type >= 6 && cal.type <= 9) {
        const std::string want = alarmTypeOf(cal.type);
        bool hit = false;
        for (const auto& rec : recognitions) {
            if (rec.cls != want) continue;
            hit = true;
            r.detected = true;
            r.confidence = rec.score;
            r.hasBox = true;
            r.bx1 = rec.x1; r.by1 = rec.y1; r.bx2 = rec.x2; r.by2 = rec.y2;
            break;
        }
        const std::string what = defectNameOf(cal.type);
        r.matched    = true;
        r.alarmValue = (hit ? "检测到" : "未检测到") + what;
        r.alarmDesc  = r.alarmValue;
        return r;
    }

    // —— type 1/2/3：偏移对齐 + 最近距离匹配 ——
    float minDist = -1.f;
    const YyRecognition* best = nullptr;
    for (const auto& rec : recognitions) {
        if (rec.cls == "broken" || rec.cls == "box_open") continue;   // 干扰类别剔除
        // 偏移对齐：识别框减图像偏移后再与标定框比对（同 Python）
        const float dist = centerDist(cal.x1, cal.y1, cal.x2, cal.y2,
                                      rec.x1 - offsetX, rec.y1 - offsetY,
                                      rec.x2 - offsetX, rec.y2 - offsetY);
        if (minDist < 0.f || dist < minDist) { minDist = dist; best = &rec; }
    }

    if (!best || minDist < 0.f || minDist > kMaxMatchDist) {
        // 失败：按 Python assemble_failure_report 输出空值；message 由组装方区分原因
        r.matched = false;
        return r;
    }

    r.matched    = true;
    r.detected   = true;
    r.confidence = best->score;                         // 命中框置信度(用于静默检测双阈值分流)
    // 画框用"当前帧坐标"的原始识别框（未减 offset）：offset 只是比对用的对齐量
    r.hasBox = true;
    r.bx1 = best->x1; r.by1 = best->y1; r.bx2 = best->x2; r.by2 = best->y2;
    r.alarmValue = convertReadResult(best->cls, best->angle, cal.range);
    r.alarmDesc  = convertReadResultDesc(best->cls, best->angle, cal.range, cal.replaceText);
    return r;
}

// ==================================================================
//  归一报告组装：字段与 Python assemble_report 一致（YongYaoCodec::encode 的输入约定）
// ==================================================================
JsonPtr assembleYyReport(const std::string& taskName,
                         const std::string& cameraSipId,
                         const std::string& cameraChannel,
                         const std::string& presetName, int presetId, int presetBusId,
                         int calType, int success, int total,
                         const YyJudgeResult& r,
                         std::int64_t tsMs,
                         const std::string& imageB64) {
    Json items = Json::array();
    Json a = Json::object();
    a["alarm_type"]  = Json(r.alarmType);
    a["alarm_value"] = Json(r.alarmValue);
    a["alarm_desc"]  = Json(r.alarmDesc);
    items.push_back(a);

    Json it = Json::object();
    it["alarm_time_stamp"] = Json(tsMs);
    it["image"]            = Json(imageB64.empty() ? std::string("PHOTO_BASE64_SLICE") : imageB64);
    it["alarm_item"]       = items;
    Json results = Json::array();
    results.push_back(it);

    Json rep = Json::object();
    rep["task_name"]      = Json(taskName);
    rep["camera_sip_id"]  = Json(cameraSipId);
    rep["camera_channel"] = Json(cameraChannel);
    Json cp = Json::object();
    cp["preset_bus_id"] = Json(presetBusId);
    cp["preset_id"]     = Json(presetId);
    cp["preset_name"]   = Json(presetName);
    rep["current_preset"] = cp;
    rep["event_type"]         = Json(0);
    rep["preset_task_success"] = Json(success);
    rep["preset_task_failed"]  = Json(0);
    rep["preset_total"]        = Json(total);
    // 失败时 message 标注原因，修正 Python 版"失败与未配置不可分"的问题（bug #3）
    rep["message"] = r.matched ? Json("") : Json("未在标定框附近(>60px)匹配到识别目标");
    rep["result"]  = results;
    return makeJson(std::move(rep));
}

} // namespace iotbox
