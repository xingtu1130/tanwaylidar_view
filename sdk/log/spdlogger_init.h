
#pragma once
#include <string>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/null_sink.h>
#include <spdlog/async.h>

namespace tanway {

// --- 安全获取 logger：存在则返回，不存在则返回一个空 logger ---
inline std::shared_ptr<spdlog::logger> GetSafeLogger(const char *name) {
  if (auto logger = spdlog::get(name))
    return logger;

  // 创建一个空 logger，不注册到全局，防止冲突
  static auto null_logger = std::make_shared<spdlog::logger>(
    "null_logger", std::make_shared<spdlog::sinks::null_sink_mt>());

  return null_logger;
}

// --- 安全日志宏：不存在 logger 时不崩溃，也不输出 ---
#define SAFE_SPDLOG_TRACE(logger_name, fmt, ...) \
  SPDLOG_LOGGER_TRACE(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

#define SAFE_SPDLOG_DEBUG(logger_name, fmt, ...) \
  SPDLOG_LOGGER_DEBUG(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

#define SAFE_SPDLOG_INFO(logger_name, fmt, ...) \
  SPDLOG_LOGGER_INFO(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

#define SAFE_SPDLOG_WARN(logger_name, fmt, ...) \
  SPDLOG_LOGGER_WARN(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

#define SAFE_SPDLOG_ERROR(logger_name, fmt, ...) \
  SPDLOG_LOGGER_ERROR(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

#define SAFE_SPDLOG_CRITICAL(logger_name, fmt, ...) \
  SPDLOG_LOGGER_CRITICAL(GetSafeLogger(logger_name), fmt, ##__VA_ARGS__)

// Initialize asynchronous spdlog logger and return the final log file path (tw_spdlog.log)
// log_level: trace/debug/info/warning/error/fatal
// log_file:  Base path or filename from configuration (consistent with original logic)
std::string InitSpdlogAsync(const std::string &log_level,
                            const std::string &log_file,
                            int log_size,
                            int log_number,
                            bool set_as_default = true,
                            const std::string &logger_name = "tanway",
                            const std::string &default_filename = "tw_log.log");

} // namespace tanway
