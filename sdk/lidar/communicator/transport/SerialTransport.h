#pragma once
#include "IControlTransport.h"
#include <atomic>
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
class SerialTransport final : public IControlTransport {
public:
  SerialTransport(std::string port, int baudRate);
  ~SerialTransport() override { Close(); }
  bool Open() override;
  void Close() override;
  bool IsOpen() const override { return opened_.load(); }
  bool SendFrame(const std::vector<uint8_t> &frame) override;
  bool ReceiveFrame(std::vector<uint8_t> &frame, int timeoutMs) override;
  void ClearReceiveBuffer() override;
private:
  std::string serial_port_;
  int baud_rate_;
  std::atomic<bool> opened_{false};
#ifdef _WIN32
  HANDLE serial_handle_ = INVALID_HANDLE_VALUE;
#else
  int serial_fd_ = -1;
#endif
  std::vector<uint8_t> rx_buffer_;
};
} // namespace tanway
