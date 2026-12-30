#include "spdlogger_init.h"
#include <spdlog/spdlog.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/async.h>
#include <unordered_map>
#include <filesystem>
#include <iostream>
#include <algorithm>
#include <memory>

namespace tanway {
std::string InitializeLogFile(const std::string &in, const std::string &default_filename = "tw_log.log") {
  if (in.empty()) return default_filename;
  // 如果包含扩展名，则直接使用原文件名
  auto pos_dot = in.find_last_of('.');
  auto pos_slash = in.find_last_of("/\\");
  bool has_ext = (pos_dot != std::string::npos && (pos_slash == std::string::npos || pos_dot > pos_slash));
  if (has_ext) {
    return in;
  } else {
    std::string base = in;
    if (base.back() != '/' && base.back() != '\\') base.push_back('/');
    base += default_filename;
    return base;
  }
}

std::string InitSpdlogAsync(const std::string &log_level,
                            const std::string &log_file,
                            int log_size,
                            int log_number,
                            bool set_as_default,
                            const std::string &logger_name,
                            const std::string &default_filename) {
  std::string spdlog_file = InitializeLogFile(log_file, default_filename);
  try {
    if (!spdlog::thread_pool()) {
      spdlog::init_thread_pool(8192, 1);
    }
    // 同名 logger 已存在时先卸掉，允许日志文件被删后再次 InitLog
    if (auto existing_logger = spdlog::get(logger_name)) {
      existing_logger->flush();
      spdlog::drop(logger_name);
    }
    auto rotating_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(spdlog_file, (size_t)log_size, log_number);
    auto async_logger = std::make_shared<spdlog::async_logger>(logger_name, rotating_sink, spdlog::thread_pool(), spdlog::async_overflow_policy::overrun_oldest);
    spdlog::register_logger(async_logger);

    if (set_as_default) {
      spdlog::set_default_logger(async_logger);
    }

    // Elodie: 只在Warning以上级别刷盘
    spdlog::flush_on(spdlog::level::warn);
    spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e][%P][%t][%l][%s:%#] %v");

    // level normalization
    std::string lvlNorm = log_level;
    std::transform(lvlNorm.begin(), lvlNorm.end(), lvlNorm.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lvlNorm == "warn")
      lvlNorm = "warning";

    static const std::unordered_map<std::string, spdlog::level::level_enum> lvlMap{
      {"trace", spdlog::level::trace},
      {"debug", spdlog::level::debug},
      {"info", spdlog::level::info},
      {"warning", spdlog::level::warn},
      {"error", spdlog::level::err},
      {"fatal", spdlog::level::critical}};
    auto itLvl = lvlMap.find(lvlNorm);
    spdlog::set_level(itLvl == lvlMap.end() ? spdlog::level::info : itLvl->second);

    // 使用对应的logger记录初始化信息
    if (set_as_default) {
      SPDLOG_INFO("spdlog async logger initialized. file: {} size_limit:{} backup: {}", spdlog_file, log_size, log_number);
    } else {
      async_logger->info("spdlog async logger initialized. file: {} size_limit:{} backup: {}", spdlog_file, log_size, log_number);
    }
    async_logger->flush();
  } catch (const std::exception &e) {
    std::cerr << "Failed to init spdlog: " << e.what() << std::endl;
  }
  return spdlog_file;
}
} // namespace tanway
