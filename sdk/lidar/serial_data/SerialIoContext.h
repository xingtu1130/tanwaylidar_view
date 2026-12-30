#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace tanway {

// 单物理串口的打开/读/写/关闭封装（一期骨架，供后续替换 LidarDevice 内联 I/O）。
class SerialIoContext {
public:
  SerialIoContext() = default;
  ~SerialIoContext();

  SerialIoContext(const SerialIoContext &) = delete;
  SerialIoContext &operator=(const SerialIoContext &) = delete;

  bool Open(const std::string &port_path, int baud_rate);
  void Close();
  bool IsOpen() const;

  int Read(uint8_t *buf, int len);
  bool Write(const uint8_t *data, int len);
  /// 内核 tty 接收队列中尚未被 read 取走的字节数；未打开或查询失败返回 -1
  int QueryDataPortPendingTtyRxBytes() const;
  /// 丢弃驱动 RX 队列中积压的旧字节（背压解除后追实时流，会跳过一次数据）
  void PurgeReceiveBuffer();

  const std::string &PortPath() const {
    return port_path_;
  }
  int BaudRate() const {
    return baud_rate_;
  }

private:
  std::string port_path_;
  int baud_rate_ = 0;
  mutable std::mutex io_mutex_;

#ifdef _WIN32
  HANDLE handle_ = INVALID_HANDLE_VALUE;
#else
  int fd_ = -1;
#endif
};

} // namespace tanway
