#pragma once

#include <cstdint>
#include <string>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "Ws2_32.lib")
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace tanway {

constexpr uint16_t kControlLidarPort = 6000;
constexpr uint16_t kControlLocalPort = 5800;

// Native UDP socket setup shared by synchronous and Asio control paths.
class UdpControlSocket {
public:
#ifdef _WIN32
  using Handle = SOCKET;
  static constexpr Handle kInvalid = INVALID_SOCKET;
#else
  using Handle = int;
  static constexpr Handle kInvalid = -1;
#endif

  UdpControlSocket() = default;
  UdpControlSocket(const UdpControlSocket &) = delete;
  UdpControlSocket &operator=(const UdpControlSocket &) = delete;
  ~UdpControlSocket() { Close(); }

  int Open() {
    if (IsOpen()) return 0;
#ifdef _WIN32
    WSADATA data{};
    const int result = WSAStartup(MAKEWORD(2, 2), &data);
    if (result != 0) return result;
    winsockStarted_ = true;
#endif
    socket_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (IsOpen()) return 0;
    const int error = LastError();
    Close();
    return error;
  }

  void Close() {
    if (IsOpen()) {
#ifdef _WIN32
      closesocket(socket_);
#else
      ::close(socket_);
#endif
      socket_ = kInvalid;
    }
#ifdef _WIN32
    if (winsockStarted_) {
      WSACleanup();
      winsockStarted_ = false;
    }
#endif
  }

  bool IsOpen() const { return socket_ != kInvalid; }
  Handle NativeHandle() const { return socket_; }

  int SetReuseAddress() {
    const int enabled = 1;
    return setsockopt(socket_, SOL_SOCKET, SO_REUSEADDR,
                      reinterpret_cast<const char *>(&enabled), sizeof(enabled)) == 0
      ? 0 : LastError();
  }

  static bool ParseEndpoint(const std::string &ip, uint16_t port, sockaddr_in &endpoint) {
    endpoint = {};
    endpoint.sin_family = AF_INET;
    endpoint.sin_port = htons(port);
    return inet_pton(AF_INET, ip.c_str(), &endpoint.sin_addr) == 1;
  }

  int Bind(const sockaddr_in &local) {
    return ::bind(socket_, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) == 0
      ? 0 : LastError();
  }

  bool SetNonBlocking() {
#ifdef _WIN32
    u_long nonblocking = 1;
    return ioctlsocket(socket_, FIONBIO, &nonblocking) == 0;
#else
    const int flags = fcntl(socket_, F_GETFL, 0);
    return flags >= 0 && fcntl(socket_, F_SETFL, flags | O_NONBLOCK) == 0;
#endif
  }

private:
  static int LastError() {
#ifdef _WIN32
    return WSAGetLastError();
#else
    return errno;
#endif
  }

  Handle socket_ = kInvalid;
#ifdef _WIN32
  bool winsockStarted_ = false;
#endif
};

} // namespace tanway
