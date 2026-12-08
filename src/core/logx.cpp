// logx.cpp — 见 logx.h: 级别/时间戳读环境变量, 整行加锁后一次 fwrite。
#if defined(_MSC_VER)
#define _CRT_SECURE_NO_WARNINGS 1     // getenv: 只读进程环境, MSVC 的 _dupenv_s 反而要手动 free
#endif
#include "iotbox/core/logx.h"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <mutex>
#include <string>

#if defined(_WIN32)
#include <direct.h>
#else
#include <sys/stat.h>
#endif

namespace iotbox {
namespace logx {
namespace {

constexpr int kSilent = 0, kError = 1, kWarn = 2, kInfo = 3, kDebug = 4;

struct Config {
    int  level     = kInfo;
    bool timestamp = false;
};

// 进程内只读一次环境变量: 日志行是热路径, 不该每行 getenv
Config readEnv() {
    Config c;
    if (const char* lv = std::getenv("IOTBOX_LOG_LEVEL")) {
        const int v = std::atoi(lv);
        if (v >= kSilent && v <= kDebug) c.level = v;
    }
    if (const char* ts = std::getenv("IOTBOX_LOG_TIME")) c.timestamp = (std::atoi(ts) != 0);
    return c;
}

const Config& config() {
    static const Config c = readEnv();
    return c;
}

std::mutex& outMutex() {
    static std::mutex m;
    return m;
}

// 文件 sink: 与 console 同一把锁写, 保证文件里行序 = 控制台行序
struct Sink {
    std::FILE*  f = nullptr;
    std::string path;
    std::size_t maxBytes = 10u * 1024 * 1024;
    int         backups  = 3;
    std::size_t written  = 0;
};
Sink& sink() {
    static Sink s;
    return s;
}

bool openSinkFile() {
    Sink& s = sink();
    s.f = std::fopen(s.path.c_str(), "ab");
    if (!s.f) return false;
    std::fseek(s.f, 0, SEEK_END);
    const long pos = std::ftell(s.f);
    s.written = pos > 0 ? static_cast<std::size_t>(pos) : 0;
    return true;
}

void rotateSink() {
    Sink& s = sink();
    if (s.f) { std::fclose(s.f); s.f = nullptr; }
    // path.N -> path.N+1 (从最老开始), 最后把 path -> path.1
    for (int i = s.backups - 1; i >= 1; --i) {
        const std::string from = s.path + "." + std::to_string(i);
        const std::string to   = s.path + "." + std::to_string(i + 1);
        std::remove(to.c_str());                 // Windows 下 rename 不覆盖已存在目标
        std::rename(from.c_str(), to.c_str());
    }
    if (s.backups >= 1) {
        const std::string first = s.path + ".1";
        std::remove(first.c_str());
        std::rename(s.path.c_str(), first.c_str());
    } else {
        std::remove(s.path.c_str());
    }
    s.written = 0;
    openSinkFile();
}

std::string stamp() {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const auto ms  = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;
    const std::time_t tt = system_clock::to_time_t(now);
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &tt);
#else
    localtime_r(&tt, &tm);
#endif
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld ",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                  tm.tm_hour, tm.tm_min, tm.tm_sec,
                  static_cast<long long>(ms.count()));
    return std::string(buf);
}

void emit(int lvl, std::FILE* out, const char* tag, const char* fmt, va_list ap) {
    if (lvl > config().level) return;

    // 两遍 vsnprintf: 先量长度再填, 避免截断(一条报告行可能带上百 KB 的尺寸注释)
    va_list apLen;
    va_copy(apLen, ap);
    const int n = std::vsnprintf(nullptr, 0, fmt, apLen);
    va_end(apLen);

    std::string body(static_cast<std::size_t>(n > 0 ? n : 0) + 1, '\0');
    std::vsnprintf(body.data(), body.size(), fmt, ap);
    body.pop_back();                                   // 去掉 vsnprintf 写的结尾 '\0'

    std::string line;
    line.reserve(body.size() + 32);
    if (config().timestamp) line += stamp();
    if (tag && *tag) {
        line += '[';
        line += tag;
        line += "] ";
    }
    line += body;
    if (line.empty() || line.back() != '\n') line += '\n';

    // 文件行与控制台同内容; 控制台没开时间戳时, 文件里补一个(落盘日志需要绝对时间)
    std::string fileLine;
    if (!config().timestamp) fileLine = stamp();
    fileLine += line;

    std::lock_guard<std::mutex> g(outMutex());
    std::fwrite(line.data(), 1, line.size(), out);
    std::fflush(out);

    Sink& s = sink();
    if (s.f) {
        if (s.written + fileLine.size() > s.maxBytes) rotateSink();
        if (s.f) {
            std::fwrite(fileLine.data(), 1, fileLine.size(), s.f);
            std::fflush(s.f);
            s.written += fileLine.size();
        }
    }
}

}  // namespace

bool setFile(const char* path, std::size_t maxBytes, int backups) {
    std::lock_guard<std::mutex> g(outMutex());
    Sink& s = sink();
    if (s.f) { std::fclose(s.f); s.f = nullptr; }
    s.path.clear();
    s.written = 0;
    if (!path || !*path) return false;
    s.path = path;
    s.maxBytes = maxBytes > 0 ? maxBytes : 10u * 1024 * 1024;
    s.backups  = backups > 0 ? backups : 0;
    // 父目录不存在就建一层(配置里只会写 logs/xxx.log 这种)
    const std::size_t slash = s.path.find_last_of("/\\");
    if (slash != std::string::npos && slash > 0) {
        const std::string dir = s.path.substr(0, slash);
#if defined(_WIN32)
        _mkdir(dir.c_str());
#else
        ::mkdir(dir.c_str(), 0755);
#endif
    }
    return openSinkFile();
}

void closeFile() {
    std::lock_guard<std::mutex> g(outMutex());
    Sink& s = sink();
    if (s.f) { std::fclose(s.f); s.f = nullptr; }
    s.written = 0;
}

void info(const char* tag, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    emit(kInfo, stdout, tag, fmt, ap);
    va_end(ap);
}

void warn(const char* tag, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    emit(kWarn, stderr, tag, fmt, ap);
    va_end(ap);
}

void error(const char* tag, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    emit(kError, stderr, tag, fmt, ap);
    va_end(ap);
}

void debug(const char* tag, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    emit(kDebug, stdout, tag, fmt, ap);
    va_end(ap);
}

}  // namespace logx
}  // namespace iotbox
