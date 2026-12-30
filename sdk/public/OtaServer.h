#pragma once

// OTA 程序与 SDK 的 TCP 对接。不创建、不调用 Start() 则不监听。
// Linux：127.0.0.1:35600，一行一个 JSON。Windows 上 Start() 返回 false。

#include <cstdint>
#include <string>

#ifdef _WIN32
#ifndef TANWAY_API_EXPORT
#ifdef TANWAY_LIBRARY
#define TANWAY_API_EXPORT __declspec(dllimport)
#else
#define TANWAY_API_EXPORT __declspec(dllexport)
#endif
#endif
#else
#ifndef TANWAY_API_EXPORT
#if defined(__has_attribute)
#if __has_attribute(visibility)
#define TANWAY_API_EXPORT __attribute__((visibility("default")))
#endif
#endif
#ifndef TANWAY_API_EXPORT
#define TANWAY_API_EXPORT
#endif
#endif
#endif

namespace tanway {

class ILidarDevice;

class TANWAY_API_EXPORT OtaServer {
public:
  explicit OtaServer(ILidarDevice &device);
  ~OtaServer();

  OtaServer(const OtaServer &) = delete;
  OtaServer &operator=(const OtaServer &) = delete;

  // 开始监听。已在监听时返回 false。ip 为空时使用 127.0.0.1。
  bool Start(const std::string &ip = "127.0.0.1", uint16_t port = 5300);
  void Stop();

private:
  struct Impl;
  Impl *impl_;
};

}  // namespace tanway
