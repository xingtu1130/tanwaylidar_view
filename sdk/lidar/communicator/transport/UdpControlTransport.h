#pragma once

#include "IControlTransport.h"
#include "communicator/control/ControlProtocol.h"
#include <chrono>
#include <thread>
#include <string>
#include <utility>

#include "UdpControlSocket.h"

namespace tanway {

// Frame transport for the synchronous control session.
class UdpControlTransport final : public IControlTransport {
public:
  enum class ReceiveMode { Framed, Datagram };

  UdpControlTransport(std::string localIp, uint16_t localPort,
                      std::string lidarIp, uint16_t lidarPort,
                      ReceiveMode mode = ReceiveMode::Framed,
                      int bindAttempts = 1, int bindRetryMs = 0)
      : localIp_(std::move(localIp)), lidarIp_(std::move(lidarIp)),
        localPort_(localPort), lidarPort_(lidarPort), mode_(mode),
        bindAttempts_(bindAttempts), bindRetryMs_(bindRetryMs) {}
  ~UdpControlTransport() override { Close(); }

  bool Open() override {
    if (IsOpen()) return true;
    sockaddr_in local{};
    if (!UdpControlSocket::ParseEndpoint(localIp_, localPort_, local) ||
        !UdpControlSocket::ParseEndpoint(lidarIp_, lidarPort_, remote_) ||
        socket_.Open() != 0) {
      Close();
      return false;
    }
    if (mode_ == ReceiveMode::Datagram) socket_.SetReuseAddress();
    for (int attempt = 0; attempt < bindAttempts_; ++attempt) {
      if (socket_.Bind(local) == 0 && socket_.SetNonBlocking()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(bindRetryMs_));
    }
    Close();
    return false;
  }

  void Close() override {
    pending_.clear();
    socket_.Close();
  }

  bool IsOpen() const override { return socket_.IsOpen(); }
  bool SendFrame(const std::vector<uint8_t> &frame) override {
    return Write(frame.data(), frame.size(), remote_);
  }
  bool ReplyFrame(const std::vector<uint8_t> &frame) override {
    return mode_ == ReceiveMode::Datagram
      ? Write(frame.data(), frame.size(), lastSender_) : SendFrame(frame);
  }
  bool ReceiveFrame(std::vector<uint8_t> &frame, int timeoutMs) override {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (IsOpen() && std::chrono::steady_clock::now() < deadline) {
      if (ControlProtocol::PopFrame(pending_, frame)) return true;
      // UDP datagrams cannot complete one another's truncated frames.
      pending_.clear();
      uint8_t data[65536];
      const int n = Read(data, sizeof(data));
      if (n < 0) return false;
      if (n > 0 && mode_ == ReceiveMode::Datagram) {
        frame.assign(data, data + n);
        return true;
      }
      if (n > 0) pending_.assign(data, data + n);
      else std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }
  void ClearReceiveBuffer() override { pending_.clear(); Flush(); }

private:
  int Read(uint8_t *data, size_t capacity) {
    if (!socket_.IsOpen()) return -1;
    sockaddr_in sender{};
#ifdef _WIN32
    int senderLength = sizeof(sender);
#else
    socklen_t senderLength = sizeof(sender);
#endif
    const int n = static_cast<int>(recvfrom(socket_.NativeHandle(), reinterpret_cast<char *>(data),
        static_cast<int>(capacity), 0, reinterpret_cast<sockaddr *>(&sender), &senderLength));
    if (n < 0) {
#ifdef _WIN32
      return WSAGetLastError() == WSAEWOULDBLOCK ? 0 : -1;
#else
      return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ? 0 : -1;
#endif
    }
    // Other devices sharing the host must not satisfy this session's ACK.
    if (mode_ == ReceiveMode::Datagram) {
      lastSender_ = sender;
      return n;
    }
    return sender.sin_addr.s_addr == remote_.sin_addr.s_addr ? n : 0;
  }

  bool Write(const uint8_t *data, size_t length, const sockaddr_in &target) {
    if (!socket_.IsOpen() || length > 65507) return false;
    return sendto(socket_.NativeHandle(), reinterpret_cast<const char *>(data), static_cast<int>(length),
        0, reinterpret_cast<const sockaddr *>(&target), sizeof(target)) == static_cast<int>(length);
  }

  void Flush() {
    uint8_t data[65536];
    // Bound draining so unrelated traffic cannot keep a command blocked forever.
    const int limit = mode_ == ReceiveMode::Datagram ? 1 : 256;
    for (int i = 0; i < limit; ++i) {
      sockaddr_in sender{};
#ifdef _WIN32
      int length = sizeof(sender);
#else
      socklen_t length = sizeof(sender);
#endif
      if (recvfrom(socket_.NativeHandle(), reinterpret_cast<char *>(data), sizeof(data), 0,
          reinterpret_cast<sockaddr *>(&sender), &length) < 0) break;
    }
  }

  UdpControlSocket socket_;
  std::string localIp_, lidarIp_;
  uint16_t localPort_, lidarPort_;
  ReceiveMode mode_;
  int bindAttempts_, bindRetryMs_;
  sockaddr_in remote_{};
  sockaddr_in lastSender_{};
  std::vector<uint8_t> pending_;
};

} // namespace tanway
