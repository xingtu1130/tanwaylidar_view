#include "ControlSession.h"
#include "ControlProtocol.h"
#include "utils.h"
#include <chrono>
#include <sstream>
#include <thread>
#include <utility>
namespace tanway {
ControlSession::ControlSession(std::unique_ptr<IControlTransport> transport, Protocol protocol)
    : transport_(std::move(transport)), protocol_(protocol) {}
bool ControlSession::Open() {
  auto transaction = BeginTransaction();
  return transport_ && (transport_->IsOpen() || transport_->Open());
}
void ControlSession::Close() {
  auto transaction = BeginTransaction();
  if (transport_) transport_->Close();
}
bool ControlSession::IsOpen() const {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  return transport_ && transport_->IsOpen();
}
bool ControlSession::ReadOneFrame(std::vector<uint8_t> &frame, int timeoutMs) {
  auto transaction = BeginTransaction();
  return transport_ && transport_->ReceiveFrame(frame, timeoutMs);
}
bool ControlSession::WriteFrame(const std::vector<uint8_t> &frame) {
  auto transaction = BeginTransaction();
  return transport_ && transport_->SendFrame(frame);
}
void ControlSession::FlushRxBuffer() {
  auto transaction = BeginTransaction();
  if (transport_) transport_->ClearReceiveBuffer();
}
namespace {

void ControlAckLog(const std::string &step) {
  UnifiedLog("TW_INFO", std::string("[S360] ") + step);
}

void ControlAckLogError(const std::string &step) {
  UnifiedLog("TW_ERR", std::string("[S360] ") + step);
}

} // namespace

void ControlSession::SetOtaAckPolicy(int retry_sleep_ms, int eb_timeout_ms) {
  auto transaction = BeginTransaction();
  active_ota_retry_sleep_ms_ = retry_sleep_ms;
  active_ota_eb_timeout_ms_ = eb_timeout_ms;
}

bool ControlSession::SendAndWaitForAck(const std::vector<uint8_t> &frame,
                                      int timeout_ms, int max_retries,
                                      uint8_t ota_sub_cmd, bool purge) {
  auto transaction = BeginTransaction();
  if (frame.size() < 36 || timeout_ms <= 0 || max_retries < 0) return false;
  return Exchange(frame, timeout_ms, max_retries, ota_sub_cmd, purge);
}

bool ControlSession::Exchange(const std::vector<uint8_t> &frame, int timeout_ms,
                              int max_retries, uint8_t ota_sub_cmd, bool purge) {
  const bool tw360 = protocol_ == Protocol::TW360;
  const uint8_t req_main = frame.size() > 24 ? frame[24] : 0;
  const uint8_t req_sub = frame.size() > 25 ? frame[25] : 0;
  const bool is_ota = ControlProtocol::IsOtaWriteSubCmd(ota_sub_cmd);
  std::ostringstream req_hex;
  req_hex << std::hex << std::uppercase << "0x" << static_cast<int>(req_main)
          << "/0x" << static_cast<int>(req_sub);

  for (int retry = 0; retry <= max_retries; ++retry) {
    if (purge && (!tw360 || retry == 0)) FlushRxBuffer();
    if (!WriteFrame(frame)) {
      ControlAckLogError("Send error: TX failed for " + req_hex.str());
      return false;
    }
    const int used_timeout_ms = timeout_ms;
    const int ack_result = WaitForAck(frame, used_timeout_ms, ota_sub_cmd);
    if (ack_result == 1) {
      if (retry > 0) {
        ControlAckLog("ACK OK for " + req_hex.str() + " (retry " + std::to_string(retry) + ")");
      }
      return true;
    }
    if (tw360 && ack_result != 0) return false;
    if (is_ota && ack_result < 0) {
      ControlAckLogError("ACK fatal error for " + req_hex.str() + ", abort without retry");
      return false;
    }
    if (retry < max_retries) {
      const char *reason = (ack_result == 3) ? "0xEB (MB time out)" : (ack_result == 2) ? "recoverable status" :
                                                                    (ack_result == 0)   ? "timeout" :
                                                                                          "error";
      const int retry_sleep_ms = active_ota_retry_sleep_ms_;
      ControlAckLog(std::string(reason) + " after " + std::to_string(used_timeout_ms) + " ms, retry sleep=" + std::to_string(retry_sleep_ms) + " ms, now retry: " + std::to_string(retry + 1) + "/" + std::to_string(max_retries) + " times (" + req_hex.str() + ")");
      if (is_ota && retry_sleep_ms > 0) {
        std::this_thread::sleep_for(
          std::chrono::milliseconds(retry_sleep_ms));
      }
    }
  }
  ControlAckLogError("Timeout after " + std::to_string(max_retries + 1) + " retries! (" + req_hex.str() + ")");
  return false;
}

bool ControlSession::ReadParameterTable(const std::vector<uint8_t> &request,
                                        std::vector<uint8_t> &data, int timeoutMs,
                                        int maxRetries) {
  auto transaction = BeginTransaction();
  data.clear();
  if (request.size() < 36 || timeoutMs <= 0 || maxRetries < 0) return false;

  const bool tw360 = protocol_ == Protocol::TW360;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
  if (!Exchange(request, timeoutMs, maxRetries, 0, !tw360)) return false;

  const size_t packetCount = tw360 ? 6 : 3;
  const size_t payloadSize = tw360 ? 128 : 256;
  constexpr size_t payloadOffset = 32;
  const auto ack = ControlProtocol::BuildAckFrame(request[25]);
  std::vector<uint8_t> table;
  table.reserve(packetCount * payloadSize);
  for (size_t i = 0; i < packetCount; ++i) {
    const int remaining = tw360
      ? static_cast<int>(std::chrono::ceil<std::chrono::milliseconds>(
          deadline - std::chrono::steady_clock::now()).count())
      : timeoutMs;
    std::vector<uint8_t> packet;
    if (remaining <= 0 || !ReadOneFrame(packet, remaining) ||
        packet.size() < payloadOffset + payloadSize) {
      UnifiedLog("TW_ERR", "QueryLidarInfo: missing or short parameter packet " +
                             std::to_string(i + 1));
      return false;
    }
    table.insert(table.end(), packet.begin() + payloadOffset,
                 packet.begin() + payloadOffset + payloadSize);
    if (!transport_->ReplyFrame(ack) && !tw360) return false;
  }
  if (!tw360) FlushRxBuffer();
  data.swap(table);
  return true;
}

int ControlSession::WaitForAck(const std::vector<uint8_t> &request_frame,
                              int timeout_ms, uint8_t ota_sub_cmd) {
  auto start = std::chrono::steady_clock::now();
  while (true) {
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start);
    if (elapsed.count() >= timeout_ms) {
      return 0;
    }
    int remain = timeout_ms - static_cast<int>(elapsed.count());
    std::vector<uint8_t> frame;
    if (!ReadOneFrame(frame, remain)) {
      continue;
    }
    if (protocol_ == Protocol::TW360)
      return ControlProtocol::CheckAck(request_frame, frame) == 1 ? 1 : -1;
    const int ack_result =
      ControlProtocol::CheckS360Ack(request_frame, frame, ota_sub_cmd);
    if (ack_result == 1) {
      return 1;
    }
    if (ack_result == 2 || ack_result == 3) {
      const uint8_t st = frame.size() > 28 ? frame[28] : 0xFF;
      std::ostringstream oss;
      oss << std::hex << std::uppercase << "received 0x" << static_cast<int>(st)
          << " (" << ControlProtocol::OtaStatusText(st) << ")";
      if (ack_result == 3) {
        oss << ", treat as timeout and resend";
      } else {
        oss << ", will resend";
      }
      ControlAckLog(oss.str());
      return ack_result;
    }
    if (ack_result < 0) {
      if (ack_result == -1 || ack_result == -2 || ack_result == -3) {
        continue;
      }
      const uint8_t st = frame.size() > 28 ? frame[28] : 0xFF;
      const uint8_t am = frame.size() > 24 ? frame[24] : 0;
      const uint8_t as = frame.size() > 25 ? frame[25] : 0;
      std::ostringstream oss;
      oss << std::hex << std::uppercase;
      oss << "ACK rejected, result=" << ack_result << ", status=0x"
          << static_cast<int>(st) << ", ack=0x" << static_cast<int>(am)
          << "/0x" << static_cast<int>(as);
      if (ControlProtocol::IsOtaWriteSubCmd(ota_sub_cmd) && st != 0xFF) {
        oss << " (" << ControlProtocol::OtaStatusText(st) << ")";
      } else if (request_frame.size() > 27 && request_frame[24] == 0xA0 && request_frame[25] == 0x51 && request_frame[27] == 0x05 && st != 0xFF) {
        oss << " (" << ControlProtocol::RingTypeStatusText(st) << ")";
      }
      ControlAckLogError(oss.str());
      return -1;
    }
    if (ack_result != 0) {
      ControlAckLogError("ACK device error, status=" + std::to_string(ack_result));
      return -1;
    }
  }
}


} // namespace tanway
