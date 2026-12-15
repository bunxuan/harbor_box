// preset_shots.cpp — 实验室快照命令：按预置位逐个转向 + 抓一张图（Snapshot），不推理、不上报
//
// 用法（在 harbor_box 根目录）：
//   iotbox_shots config/config.json
//   iotbox_shots config/config.json --ip 192.168.31.197 --user admin --pass xxx
//   iotbox_shots config/config.json --presets 1,2,3 --channel 1 --dwell 3000 --out shots
//
// 为什么单独一个入口：确认"某个预置位对着什么"不需要模型、标定、编排、报告，
//   只要 转向 -> 停稳 -> ISAPI 抓一张。先用它把点位看清楚，再去配标定表。
// 与 iotbox_lab 的区别：lab 走完整巡检链（要标定、要模型、会出报告），这里是纯设备操作。
#include "iotbox/core/common.h"
#include "iotbox/core/json.h"
#include "iotbox/core/logx.h"
#include "iotbox/driver/driver.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

using namespace iotbox;

namespace {

std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return {};
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

// "1,2,3" / "1 2 3" / "1;2;3" 都认：非数字字符一律当分隔符
std::vector<int> parsePresets(const std::string& s) {
    std::vector<int> out;
    int  cur = 0;
    bool has = false;
    for (const char c : s) {
        if (c >= '0' && c <= '9') {
            cur = cur * 10 + (c - '0');
            has = true;
        } else if (has) {
            out.push_back(cur);
            cur = 0;
            has = false;
        }
    }
    if (has) out.push_back(cur);
    return out;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <config.json> [--presets 1,2,3] [--channel N] "
                    "[--dwell MS] [--out DIR] [--ip IP] [--user U] [--pass P]\n",
                    argc > 0 ? argv[0] : "iotbox_shots");
        return 2;
    }

    const std::string cfgPath = argv[1];
    std::vector<int>  presets{1, 2, 3};   // 实验室默认：预置位 1/2/3
    int         channel = 1;
    int         dwellMs = 3000;           // 快照只看画面，不需要巡检的 10s 驻留
    std::string outDir  = "shots";
    std::string ipOverride, userOverride, passOverride;

    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--presets" && i + 1 < argc)      presets = parsePresets(argv[++i]);
        else if (a == "--channel" && i + 1 < argc) channel = std::atoi(argv[++i]);
        else if (a == "--dwell"   && i + 1 < argc) dwellMs = std::atoi(argv[++i]);
        else if (a == "--out"     && i + 1 < argc) outDir  = argv[++i];
        else if (a == "--ip"      && i + 1 < argc) ipOverride   = argv[++i];
        else if (a == "--user"    && i + 1 < argc) userOverride = argv[++i];
        else if (a == "--pass"    && i + 1 < argc) passOverride = argv[++i];
        else {
            logx::warn("shots", "unknown arg: %s", a.c_str());
            return 2;
        }
    }
    if (presets.empty()) {
        logx::warn("shots", "--presets 里没有有效编号");
        return 2;
    }
    if (dwellMs < 0) dwellMs = 0;

    // —— 只读直连设备要用的几个字段：本命令不装 calibration/model，也不起 Runtime ——
    const std::string text = readFile(cfgPath);
    if (text.empty()) {
        logx::warn("shots", "读不到配置: %s", cfgPath.c_str());
        return 3;
    }
    JsonPtr root = Json::parse(text);
    if (!root || !root->isObject()) {
        logx::warn("shots", "配置不是 JSON 对象: %s", cfgPath.c_str());
        return 3;
    }

    const std::string ip   = ipOverride.empty()   ? root->at("nvr_ip").asString()        : ipOverride;
    const std::string user = userOverride.empty() ? root->at("nvr_username").asString("admin")
                                                  : userOverride;
    const std::string pass = passOverride.empty() ? root->at("nvr_password").asString()  : passOverride;
    const int capW = static_cast<int>(root->at("nvr_capture_width").asInt(960));
    const int capH = static_cast<int>(root->at("nvr_capture_height").asInt(540));
    const int slots = static_cast<int>(root->at("frame_pool_slots").asInt(24));
    const std::size_t frameBytes =
        static_cast<std::size_t>(root->at("frame_pool_bytes").asInt(524288));

    if (ip.empty() || pass.empty()) {
        logx::warn("shots", "配置缺 nvr_ip / nvr_password（可用 --ip/--user/--pass 覆盖）");
        return 3;
    }

    CurlCliNvrHttpClient http(user, pass, 10);
    NvrDevice nvr(static_cast<std::uint32_t>(slots > 0 ? slots : 8), frameBytes);
    nvr.setHttpClient(&http);
    nvr.configureNvr(ip, user, pass, channel, capW, capH);

    DeviceConfig dc;
    dc.id   = 9101;
    dc.type = DeviceType::NVR;
    dc.name = "lab-shots";
    if (nvr.open(dc) != 0) {
        logx::warn("shots", "NvrDevice open 失败");
        return 5;
    }

    std::error_code ec;
    std::filesystem::create_directories(outDir, ec);
    if (ec)
        logx::warn("shots", "建目录失败 %s: %s", outDir.c_str(), ec.message().c_str());

    logx::info("shots", "nvr=%s ch=%d presets=%zu dwell=%dms out=%s algo=Snapshot(只抓图)",
               ip.c_str(), channel, presets.size(), dwellMs, outDir.c_str());

    int okCount = 0;
    for (const int sn : presets) {
        // 1) 转向：走 NvrDevice::control -> ISAPI presets/{sn}/goto
        JsonPtr args = std::make_shared<Json>(Json::object());
        (*args)["action"]   = Json("gotoPreset");
        (*args)["channel"]  = Json(channel);
        (*args)["presetSn"] = Json(sn);

        Message cmd;
        cmd.type = MsgType::COMMAND;
        if (nvr.control(cmd, args) != 0) {
            logx::warn("shots", "preset %d: goto 下发失败（云台没转）", sn);
            continue;
        }

        // 2) 停稳：云台转动 + 自动光圈收敛
        std::this_thread::sleep_for(std::chrono::milliseconds(dwellMs));

        // 3) 抓图：ISAPI picture -> JPEG 原样进帧槽，再落盘
        YyCaptureMeta meta;
        FrameHandle   h;
        if (!nvr.snapshot(channel, capW, capH, meta, h)) {
            logx::warn("shots", "preset %d: 抓图失败", sn);
            continue;
        }

        FrameMeta fm;
        std::string path;
        bool wrote = false;
        const void* p = nvr.pool().map(h);
        if (p && nvr.pool().getMeta(h, fm) && fm.bytesUsed > 0) {
            path = outDir + "/ch" + std::to_string(channel) +
                   "_preset-" + std::to_string(sn) + ".jpg";
            std::ofstream of(path, std::ios::binary);
            if (of) {
                of.write(static_cast<const char*>(p),
                         static_cast<std::streamsize>(fm.bytesUsed));
                wrote = of.good();
            }
        }
        nvr.pool().release(h);

        if (!wrote) {
            logx::warn("shots", "preset %d: 落盘失败", sn);
            continue;
        }
        logx::info("shots", "preset %-3d -> %s  (%u bytes, %ux%u)",
                   sn, path.c_str(), fm.bytesUsed, fm.width, fm.height);
        ++okCount;
    }

    logx::info("shots", "done: %d/%zu 张成功", okCount, presets.size());
    nvr.close();
    return okCount == static_cast<int>(presets.size()) ? 0 : 7;
}