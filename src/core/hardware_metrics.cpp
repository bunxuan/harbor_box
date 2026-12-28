// hardware_metrics.cpp — 进程内 CPU/NPU 只读采样实现（Linux 真值 + Windows 进程级兜底）
#include "iotbox/core/hardware_metrics.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dirent.h>
#include <unistd.h>
#endif

namespace iotbox {
namespace {

// /proc 文件很小；一次最多读 4KiB，避免异常设备节点拖住采样线程。
bool readSmallFile(const std::string& path, std::string& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    char buf[4096];
    f.read(buf, static_cast<std::streamsize>(sizeof(buf)));
    const auto n = f.gcount();
    if (n <= 0) return false;
    out.assign(buf, static_cast<std::size_t>(n));
    return true;
}

#ifndef _WIN32
std::string parseComm(const std::string& statLine) {
    const auto lp = statLine.find('(');
    const auto rp = statLine.rfind(')');
    if (lp == std::string::npos || rp == std::string::npos || rp <= lp + 1) return "?";
    return statLine.substr(lp + 1, rp - lp - 1);
}

bool readProcTicks(const std::string& path, std::uint64_t& ticks, std::string* comm) {
    std::string text;
    if (!readSmallFile(path, text)) return false;
    if (!parseProcStatCpuTicks(text, ticks)) return false;
    if (comm) *comm = parseComm(text);
    return true;
}

std::vector<int> listThreadIds() {
    std::vector<int> tids;
    DIR* d = ::opendir("/proc/self/task");
    if (!d) return tids;
    while (dirent* e = ::readdir(d)) {
        if (!e->d_name[0] || e->d_name[0] == '.') continue;
        char* end = nullptr;
        const long v = std::strtol(e->d_name, &end, 10);
        if (end && *end == '\0' && v > 0) tids.push_back(static_cast<int>(v));
    }
    ::closedir(d);
    return tids;
}
#else
std::uint64_t fileTimeToU64(const FILETIME& ft) {
    return (static_cast<std::uint64_t>(ft.dwHighDateTime) << 32) | ft.dwLowDateTime;
}

bool readProcessCpu100ns(std::uint64_t& total) {
    FILETIME creation{}, exitTime{}, kernel{}, user{};
    if (!::GetProcessTimes(::GetCurrentProcess(), &creation, &exitTime, &kernel, &user))
        return false;
    total = fileTimeToU64(kernel) + fileTimeToU64(user);
    return true;
}
#endif

void fillNpuMetrics(const std::vector<std::string>& paths, HardwareMetrics& m) {
    m.npuAvailable = false;
    m.npuLoadPercent = 0.0;
    m.npuSource.clear();
    m.npuError.clear();
    if (paths.empty()) {
        m.npuError = "no NPU load path configured (set IOTBOX_NPU_LOAD_PATH)";
        return;
    }
    std::string tried;
    for (const auto& path : paths) {
        std::string text;
        if (!readSmallFile(path, text)) {
            tried += path + ": unreadable; ";
            continue;
        }
        double pct = 0.0;
        if (parseNpuLoadText(text, pct)) {
            m.npuAvailable = true;
            m.npuLoadPercent = pct;
            m.npuSource = path;
            return;
        }
        tried += path + ": unrecognized load format; ";
    }
    if (tried.size() >= 2) tried.resize(tried.size() - 2);
    m.npuError = std::move(tried);
}

const char* npuEnvPath() {
#ifdef _WIN32
    static char buf[1024] = {0};
    std::size_t len = 0;
    if (::getenv_s(&len, buf, sizeof(buf), "IOTBOX_NPU_LOAD_PATH") != 0 || len == 0)
        return nullptr;
    return buf;
#else
    const char* env = std::getenv("IOTBOX_NPU_LOAD_PATH");
    return (env && *env) ? env : nullptr;
#endif
}

} // namespace

bool parseProcStatCpuTicks(const std::string& statLine, std::uint64_t& ticks) {
    const auto rp = statLine.rfind(')');
    if (rp == std::string::npos) return false;
    std::istringstream iss(statLine.substr(rp + 1));
    std::vector<std::string> f;
    std::string tok;
    while (iss >> tok) f.push_back(tok);
    if (f.size() <= 12) return false;
    char* e1 = nullptr;
    char* e2 = nullptr;
    const auto u = std::strtoull(f[11].c_str(), &e1, 10);
    const auto s = std::strtoull(f[12].c_str(), &e2, 10);
    if (!e1 || *e1 != '\0' || !e2 || *e2 != '\0') return false;
    ticks = static_cast<std::uint64_t>(u) + static_cast<std::uint64_t>(s);
    return true;
}

bool parseNpuLoadText(const std::string& text, double& percent) {
    // 1) 含 '%' 的 debugfs 文本：把所有百分数取平均。
    std::vector<double> pcts;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] != '%') continue;
        std::size_t end = i;
        while (end > 0 && std::isspace(static_cast<unsigned char>(text[end - 1]))) --end;
        std::size_t start = end;
        while (start > 0) {
            const unsigned char c = static_cast<unsigned char>(text[start - 1]);
            if (std::isdigit(c) || c == '.' || c == '-') --start;
            else break;
        }
        if (start >= end) continue;
        const std::string tok = text.substr(start, end - start);
        char* ep = nullptr;
        const double v = std::strtod(tok.c_str(), &ep);
        if (ep && *ep == '\0' && std::isfinite(v)) pcts.push_back(v);
    }
    if (!pcts.empty()) {
        double sum = 0.0;
        for (double v : pcts) sum += std::max(0.0, std::min(100.0, v));
        percent = sum / static_cast<double>(pcts.size());
        return true;
    }

    // 2) devfreq 常见格式 "12@1000000000Hz" 或纯数字 "45"。
    const char* p = text.c_str();
    while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) return false;
    char* end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p || !std::isfinite(v) || v < 0.0 || v > 100.0) return false;
    while (*end && std::isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end != '\0' && *end != '@' && *end != '%') return false;
    percent = v;
    return true;
}

struct HardwareSampler::Impl {
    std::vector<std::string> npuPaths;
    std::size_t maxThreads = 5;
    std::chrono::steady_clock::time_point lastWall;
    bool haveBaseline = false;

#ifdef _WIN32
    std::uint64_t lastCpu100ns = 0;
#else
    long clkTck = 100;
    std::uint64_t lastProcessTicks = 0;
    struct ThreadBaseline {
        std::uint64_t ticks = 0;
        std::string name;
    };
    std::unordered_map<int, ThreadBaseline> lastThreads;
#endif
};

HardwareSampler::HardwareSampler(std::vector<std::string> npuLoadPaths, std::size_t maxThreads)
    : impl_(new Impl()) {
    impl_->maxThreads = maxThreads;
    if (!npuLoadPaths.empty()) {
        impl_->npuPaths = std::move(npuLoadPaths);
    } else if (const char* env = npuEnvPath()) {
        impl_->npuPaths.push_back(env);
    } else {
#ifndef _WIN32
        impl_->npuPaths.push_back("/sys/kernel/debug/rknpu/load");
        impl_->npuPaths.push_back("/sys/class/devfreq/fdab0000.npu/load");
#endif
    }
    impl_->lastWall = std::chrono::steady_clock::now();
#ifdef _WIN32
    impl_->haveBaseline = readProcessCpu100ns(impl_->lastCpu100ns);
#else
    const long hz = ::sysconf(_SC_CLK_TCK);
    if (hz > 0) impl_->clkTck = hz;
    impl_->haveBaseline = readProcTicks("/proc/self/stat", impl_->lastProcessTicks, nullptr);
#endif
}

HardwareSampler::~HardwareSampler() = default;

HardwareMetrics HardwareSampler::sample() {
    HardwareMetrics m;
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - impl_->lastWall).count();
    m.sampleWindowSec = dt > 0.0 ? dt : 0.0;

#ifdef _WIN32
    std::uint64_t cur = 0;
    if (readProcessCpu100ns(cur)) {
        m.cpuAvailable = true;
        m.processCpuTimeMs = cur / 10000ULL;
        if (impl_->haveBaseline && dt > 1e-6 && cur >= impl_->lastCpu100ns) {
            const std::uint64_t delta = cur - impl_->lastCpu100ns;
            m.processCpuPercent = (static_cast<double>(delta) / 1e7) / dt * 100.0;
        }
        impl_->lastCpu100ns = cur;
        impl_->haveBaseline = true;
    } else {
        m.cpuError = "GetProcessTimes failed";
    }
#else
    std::uint64_t cur = 0;
    if (readProcTicks("/proc/self/stat", cur, nullptr)) {
        m.cpuAvailable = true;
        m.processCpuTimeMs = cur * 1000ULL / static_cast<std::uint64_t>(impl_->clkTck);
        if (impl_->haveBaseline && dt > 1e-6 && cur >= impl_->lastProcessTicks) {
            const std::uint64_t delta = cur - impl_->lastProcessTicks;
            m.processCpuPercent = (static_cast<double>(delta) / static_cast<double>(impl_->clkTck)) / dt * 100.0;
        }
        impl_->lastProcessTicks = cur;
        impl_->haveBaseline = true;

        if (impl_->maxThreads > 0) {
            std::unordered_map<int, Impl::ThreadBaseline> next;
            for (int tid : listThreadIds()) {
                const std::string statPath = "/proc/self/task/" + std::to_string(tid) + "/stat";
                std::uint64_t tticks = 0;
                std::string comm;
                if (!readProcTicks(statPath, tticks, &comm)) continue;
                auto it = impl_->lastThreads.find(tid);
                if (it != impl_->lastThreads.end() && dt > 1e-6 && tticks >= it->second.ticks) {
                    const std::uint64_t delta = tticks - it->second.ticks;
                    const double pct = (static_cast<double>(delta) / static_cast<double>(impl_->clkTck)) / dt * 100.0;
                    if (pct >= 0.005) m.threads.push_back(CpuThreadMetrics{tid, comm, pct});
                }
                next.emplace(tid, Impl::ThreadBaseline{tticks, comm});
            }
            std::sort(m.threads.begin(), m.threads.end(),
                      [](const CpuThreadMetrics& a, const CpuThreadMetrics& b) {
                          return a.cpuPercent > b.cpuPercent;
                      });
            if (m.threads.size() > impl_->maxThreads) m.threads.resize(impl_->maxThreads);
            impl_->lastThreads = std::move(next);
        }
    } else {
        m.cpuError = "cannot read /proc/self/stat";
    }
#endif
    impl_->lastWall = now;
    fillNpuMetrics(impl_->npuPaths, m);
    return m;
}

std::string formatHardwareMetrics(const HardwareMetrics& m) {
    std::string out = "========== HARBOR HARDWARE METRICS ==========\n[Hardware]\n";
    char buf[320];
    if (m.cpuAvailable) {
        const int n = std::snprintf(
            buf, sizeof(buf),
            "  CPU Usage:   %.2f%% (process, 100%%=1 core; window %.2fs; total %.2fs)\n",
            m.processCpuPercent, m.sampleWindowSec,
            static_cast<double>(m.processCpuTimeMs) / 1000.0);
        if (n > 0) out.append(buf, static_cast<std::size_t>(n));
        if (!m.threads.empty()) {
            out += "  CPU Threads:\n";
            for (const auto& t : m.threads) {
                const int tn = std::snprintf(
                    buf, sizeof(buf), "    tid %d  %-16s  %.2f%%\n",
                    t.tid, t.name.c_str(), t.cpuPercent);
                if (tn > 0) out.append(buf, static_cast<std::size_t>(tn));
            }
        }
    } else {
        out += "  CPU Usage:   unavailable";
        if (!m.cpuError.empty()) out += " (" + m.cpuError + ")";
        out += "\n";
    }
    if (m.npuAvailable) {
        const int n = std::snprintf(
            buf, sizeof(buf), "  NPU Usage:   %.2f%% (source=%s)\n",
            m.npuLoadPercent, m.npuSource.c_str());
        if (n > 0) out.append(buf, static_cast<std::size_t>(n));
    } else {
        out += "  NPU Usage:   unavailable";
        if (!m.npuError.empty()) out += " (" + m.npuError + ")";
        out += "\n";
    }
    out += "=============================================\n";
    return out;
}

} // namespace iotbox