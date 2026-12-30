#pragma once
#include "communicator/transport/IControlTransport.h"
#include <memory>
#include <mutex>

namespace tanway {
class ControlSession {
public:
  enum class Protocol { S360, TW360 };
  explicit ControlSession(std::unique_ptr<IControlTransport> transport,
                          Protocol protocol = Protocol::S360);
  ~ControlSession() { Close(); }
  using Transaction = std::unique_lock<std::recursive_mutex>;
  Transaction BeginTransaction() { return Transaction(mutex_); }
  bool Open();
  void Close();
  bool IsOpen() const;
  bool ReadOneFrame(std::vector<uint8_t> &frame, int timeoutMs);
  bool WriteFrame(const std::vector<uint8_t> &frame);
  void FlushRxBuffer();
  void SetOtaAckPolicy(int retrySleepMs, int ebTimeoutMs);
  bool SendAndWaitForAck(const std::vector<uint8_t> &frame, int timeoutMs,
                        int maxRetries, uint8_t otaSubCmd = 0, bool purge = true);
  bool ReadParameterTable(const std::vector<uint8_t> &request,
                          std::vector<uint8_t> &data, int timeoutMs, int maxRetries);
private:
  bool Exchange(const std::vector<uint8_t> &frame, int timeoutMs, int maxRetries,
                uint8_t otaSubCmd, bool purge);
  int WaitForAck(const std::vector<uint8_t> &request, int timeoutMs, uint8_t otaSubCmd);
  std::unique_ptr<IControlTransport> transport_;
  const Protocol protocol_;
  mutable std::recursive_mutex mutex_;
  int active_ota_retry_sleep_ms_ = 1000;
  int active_ota_eb_timeout_ms_ = 10000;
};
} // namespace tanway
