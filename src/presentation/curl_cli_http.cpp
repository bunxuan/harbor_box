// curl_cli_http.cpp — 生产环境 HTTP 上报桥接（调用系统 curl）
//
// 与 NVR 的 CurlCliNvrHttpClient 采用同一策略：不在 C++ 里绑 libcurl，
// 先用系统 curl 把已经编码好的 JSON POST 出去，返回 HTTP 状态码。
// 现场自签 HTTPS 用 -k；正式 PKI 可去掉 --insecure。
#include "iotbox/presentation/presentation.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace iotbox {
namespace {

std::string shellQuote(const std::string& s) {
#ifdef _WIN32
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += "\\\"";
        else out += c;
    }
    out += "\"";
    return out;
#else
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') out += "'\\''";
        else out += c;
    }
    out += "'";
    return out;
#endif
}

} // namespace

int CurlCliHttpClient::post(const std::string& url, const std::string& token,
                            const std::string& body) {
    if (url.empty()) return 0;

    // 请求体可能含引号/中文/换行；写临时文件，命令行只传路径，避免 shell 拼接正文。
#ifdef _WIN32
    char tmpDir[MAX_PATH];
    char tmpFile[MAX_PATH];
    if (!GetTempPathA(MAX_PATH, tmpDir) ||
        !GetTempFileNameA(tmpDir, "iotbox", 0, tmpFile)) {
        return 0;
    }
    const std::string tempPath = tmpFile;
#else
    char tmpl[] = "/tmp/iotbox_report_XXXXXX";
    const int fd = mkstemp(tmpl);
    if (fd < 0) return 0;
    close(fd);
    const std::string tempPath = tmpl;
#endif
    {
        std::ofstream f(tempPath, std::ios::binary);
        if (!f) return 0;
        f.write(body.data(), static_cast<std::streamsize>(body.size()));
    }

#ifdef _WIN32
    const std::string nullOut = "NUL";
#else
    const std::string nullOut = "/dev/null";
#endif

    // 与 Python requests 版对齐：永耀网关前面可能有 WAF，缺 UA/Accept-Language 会被判非浏览器请求
    std::string cmd = "curl --silent --show-error --insecure --max-time " +
                      std::to_string(timeoutSec_) + " --output " + shellQuote(nullOut) +
                      " --write-out \"%{http_code}\" -H " +
                      shellQuote("Content-Type: application/json") +
                      " -H " + shellQuote("User-Agent: Mozilla/5.0 (Windows NT 10.0; Win64; x64) "
                                          "AppleWebKit/537.36 (KHTML, like Gecko) "
                                          "Chrome/140.0.0.0 Safari/537.36 Edg/140.0.0.0") +
                      " -H " + shellQuote("Accept-Language: zh-CN,zh;q=0.9,en;q=0.8,"
                                          "en-GB;q=0.7,en-US;q=0.6") +
                      " -H " + shellQuote("Connection: keep-alive");
    if (!token.empty()) {
        cmd += " -H " + shellQuote("token: " + token);
    }
    cmd += " --data-binary @" + shellQuote(tempPath) + " " + shellQuote(url);

#ifdef _WIN32
    FILE* p = _popen(cmd.c_str(), "r");
#else
    FILE* p = popen(cmd.c_str(), "r");
#endif
    int code = 0;
    if (p) {
        char line[32] = {0};
        if (std::fgets(line, sizeof(line), p)) code = std::atoi(line);
#ifdef _WIN32
        _pclose(p);
#else
        pclose(p);
#endif
    }
    std::remove(tempPath.c_str());
    return code;
}

// 图片上传：multipart/form-data，image 走文件、其余走普通表单字段。
//   - 图片先落临时文件：命令行只传路径，避免把二进制拼进 shell；
//   - 显式 ;type=image/jpeg，不依赖临时文件扩展名；
//   - 免鉴权，不带头字段（接口文档明确无需 token）；
//   - SILENT 多传 result_text（服务端校验非空）与 confidence。
int CurlCliImageUploader::upload(const ImageUploadRequest& req) {
    if (req.url.empty() || !req.jpeg || req.len == 0) return 0;
    if (req.kind == ImageUploadKind::SILENT && req.resultText.empty()) return 0;  // 服务端必拒

#ifdef _WIN32
    char tmpDir[MAX_PATH];
    char tmpFile[MAX_PATH];
    if (!GetTempPathA(MAX_PATH, tmpDir) ||
        !GetTempFileNameA(tmpDir, "iotboximg", 0, tmpFile)) {
        return 0;
    }
    const std::string tmpBase = tmpFile;
#else
    char tmpl[] = "/tmp/iotbox_img_XXXXXX";
    const int fd = mkstemp(tmpl);
    if (fd < 0) return 0;
    close(fd);
    const std::string tmpBase = tmpl;
#endif
    // 带 .jpg 后缀：服务端常按文件名判类型，光靠 part 的 Content-Type 不够稳。
    std::remove(tmpBase.c_str());
    const std::string tempPath = tmpBase + ".jpg";
    {
        std::ofstream f(tempPath, std::ios::binary);
        if (!f) { std::remove(tempPath.c_str()); return 0; }
        f.write(reinterpret_cast<const char*>(req.jpeg), static_cast<std::streamsize>(req.len));
        if (!f) { std::remove(tempPath.c_str()); return 0; }
    }

#ifdef _WIN32
    const std::string nullOut = "NUL";
#else
    const std::string nullOut = "/dev/null";
#endif

    char conf[32];
    std::snprintf(conf, sizeof(conf), "%.2f", req.confidence);

    std::string cmd = "curl --silent --show-error --insecure --max-time " +
                      std::to_string(timeoutSec_) + " --output " + shellQuote(nullOut) +
                      " --write-out \"%{http_code}\"" +
                      " -F " + shellQuote("image=@" + tempPath + ";type=image/jpeg") +
                      " -F " + shellQuote("channel=" + req.channel) +
                      " -F " + shellQuote("preset_sn=" + std::to_string(req.presetSn));
    if (!req.captureTime.empty())
        cmd += " -F " + shellQuote("capture_time=" + req.captureTime);
    if (req.kind == ImageUploadKind::SILENT) {
        cmd += " -F " + shellQuote("result_text=" + req.resultText);
        cmd += " -F " + shellQuote(std::string("confidence=") + conf);
    }
    cmd += " " + shellQuote(req.url);

#ifdef _WIN32
    FILE* p = _popen(cmd.c_str(), "r");
#else
    FILE* p = popen(cmd.c_str(), "r");
#endif
    int code = 0;
    if (p) {
        char line[32] = {0};
        if (std::fgets(line, sizeof(line), p)) code = std::atoi(line);
#ifdef _WIN32
        _pclose(p);
#else
        pclose(p);
#endif
    }
    std::remove(tempPath.c_str());
    return code;
}

} // namespace iotbox
