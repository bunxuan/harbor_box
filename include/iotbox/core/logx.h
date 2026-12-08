// logx.h — 轻量日志: 一个 tag + printf 同签名。不建类, 不做 sink 抽象。
//
//   输出: "[tag] body\n"; tag 传 "" 时整行由 fmt 自带前缀
//   (用于 "[preset 3/bus 7] ..." 这种把变量塞进前缀的老格式, 保住 grep 习惯)。
//
//   级别: 环境变量 IOTBOX_LOG_LEVEL = 0(静默) / 1(error) / 2(warn) / 3(info) / 4(debug),
//         缺省 3; IOTBOX_LOG_TIME=1 时每行前加 "YYYY-MM-DD HH:MM:SS.mmm "。
//   info/debug 走 stdout, warn/error 走 stderr; 每行 fflush, 崩溃/断电也能留下最后一行。
//   换行由本模块补, 调用方 fmt 里不用写 '\n'。
#ifndef IOTBOX_CORE_LOGX_H
#define IOTBOX_CORE_LOGX_H

#if defined(__GNUC__) || defined(__clang__)
#define IOTBOX_LOGX_ATTR(fmtIdx, argIdx) __attribute__((format(printf, fmtIdx, argIdx)))
#else
#define IOTBOX_LOGX_ATTR(fmtIdx, argIdx)
#endif

namespace iotbox {
namespace logx {

void info (const char* tag, const char* fmt, ...) IOTBOX_LOGX_ATTR(2, 3);
void warn (const char* tag, const char* fmt, ...) IOTBOX_LOGX_ATTR(2, 3);
void error(const char* tag, const char* fmt, ...) IOTBOX_LOGX_ATTR(2, 3);
void debug(const char* tag, const char* fmt, ...) IOTBOX_LOGX_ATTR(2, 3);

}  // namespace logx
}  // namespace iotbox

#endif  // IOTBOX_CORE_LOGX_H
