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

} // namespace iotbox
