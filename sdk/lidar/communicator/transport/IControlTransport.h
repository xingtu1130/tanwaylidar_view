#pragma once
#include <cstdint>
#include <vector>

namespace tanway {
// Complete-frame IO only. Concrete transports own connection settings.
class IControlTransport {
public:
  virtual ~IControlTransport() = default;
  virtual bool Open() = 0;
  virtual void Close() = 0;
  virtual bool IsOpen() const = 0;
  virtual bool SendFrame(const std::vector<uint8_t> &frame) = 0;
  virtual bool ReplyFrame(const std::vector<uint8_t> &frame) { return SendFrame(frame); }
  virtual bool ReceiveFrame(std::vector<uint8_t> &frame, int timeoutMs) = 0;
  virtual void ClearReceiveBuffer() = 0;
};
} // namespace tanway
