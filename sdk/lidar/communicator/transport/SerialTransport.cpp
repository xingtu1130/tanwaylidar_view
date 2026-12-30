#include "SerialTransport.h"

#include "communicator/control/ControlProtocol.h"
#include "spdlogger_init.h"
#include "utils.h"
#include "SerialCrc16.h"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

#ifdef __linux__
#include <asm/termbits.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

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
namespace {
#ifdef _WIN32
std::string NormalizeWindowsComPort(const std::string &port) {
  if (port.empty()) {
    return port;
  }
  if (port.find("\\\\.\\") != std::string::npos) {
    return port;
  }
  return "\\\\.\\" + port;
}
#endif
}

SerialTransport::SerialTransport(std::string port, int baudRate)
    : serial_port_(std::move(port)), baud_rate_(baudRate) {}

bool SerialTransport::Open() {
  if (IsOpen()) return true;
  const auto &serial_port = serial_port_;
  const int baud_rate = baud_rate_;
#ifdef _WIN32
  const std::string target_port = NormalizeWindowsComPort(serial_port);
  serial_handle_ =
    CreateFileA(target_port.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL,
                OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
  if (serial_handle_ == INVALID_HANDLE_VALUE) {
    UnifiedLog("TW_ERR", "Open serial port failed: " + serial_port + " (WinErr=" + std::to_string(GetLastError()) + ")");
    return false;
  }

  if (!SetupComm(serial_handle_, 256 * 1024, 256 * 1024)) {
    UnifiedLog("TW_ERR", "SetupComm failed: " + serial_port + " (WinErr=" + std::to_string(GetLastError()) + ")");
    CloseHandle(serial_handle_);
    serial_handle_ = INVALID_HANDLE_VALUE;
    return false;
  }

  DCB dcb = {0};
  dcb.DCBlength = sizeof(dcb);
  if (!GetCommState(serial_handle_, &dcb)) {
    UnifiedLog("TW_ERR", "GetCommState failed: " + serial_port + " (WinErr=" + std::to_string(GetLastError()) + ")");
    CloseHandle(serial_handle_);
    serial_handle_ = INVALID_HANDLE_VALUE;
    return false;
  }

  dcb.BaudRate = static_cast<DWORD>(baud_rate);
  dcb.ByteSize = 8;
  dcb.StopBits = ONESTOPBIT;
  dcb.Parity = NOPARITY;
  dcb.fBinary = TRUE;
  dcb.fParity = FALSE;
  dcb.fOutxCtsFlow = FALSE;
  dcb.fOutxDsrFlow = FALSE;
  dcb.fDtrControl = DTR_CONTROL_ENABLE;
  dcb.fRtsControl = RTS_CONTROL_ENABLE;

  if (!SetCommState(serial_handle_, &dcb)) {
    UnifiedLog("TW_ERR", "SetCommState failed: " + serial_port + " baud=" + std::to_string(baud_rate) + " (WinErr=" + std::to_string(GetLastError()) + ")");
    CloseHandle(serial_handle_);
    serial_handle_ = INVALID_HANDLE_VALUE;
    return false;
  }

  COMMTIMEOUTS timeouts = {0};
  timeouts.ReadIntervalTimeout = MAXDWORD;
  timeouts.ReadTotalTimeoutMultiplier = 0;
  timeouts.ReadTotalTimeoutConstant = 0;
  timeouts.WriteTotalTimeoutMultiplier = 0;
  timeouts.WriteTotalTimeoutConstant = 0;
  SetCommTimeouts(serial_handle_, &timeouts);
  PurgeComm(serial_handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
#else
  int fd = open(serial_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    UnifiedLog("TW_ERR", "Open serial port failed: " + serial_port);
    return false;
  }

  struct termios2 tio2 {};
  if (ioctl(fd, TCGETS2, &tio2) != 0) {
    close(fd);
    UnifiedLog("TW_ERR", "TCGETS2 failed");
    return false;
  }

  tio2.c_cflag &= ~CBAUD;
  tio2.c_cflag |= BOTHER;
  tio2.c_cflag |= (CLOCAL | CREAD);
  tio2.c_cflag &= ~PARENB;
  tio2.c_cflag &= ~CSTOPB;
  tio2.c_cflag &= ~CSIZE;
  tio2.c_cflag |= CS8;
  tio2.c_cflag &= ~CRTSCTS;

  tio2.c_iflag &= ~(IXON | IXOFF | IXANY | INLCR | ICRNL | IGNCR);
  tio2.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tio2.c_oflag &= ~OPOST;

  tio2.c_cc[VMIN] = 0;
  tio2.c_cc[VTIME] = 0;
  tio2.c_ispeed = baud_rate;
  tio2.c_ospeed = baud_rate;

  if (ioctl(fd, TCSETS2, &tio2) != 0) {
    close(fd);
    UnifiedLog("TW_ERR", "TCSETS2 failed");
    return false;
  }

  ioctl(fd, TCFLSH, TCIOFLUSH);
  serial_fd_ = fd;
#endif

  opened_.store(true);
  return true;
}
void SerialTransport::Close() {
  rx_buffer_.clear();
#ifdef _WIN32
  if (serial_handle_ != INVALID_HANDLE_VALUE) {
    CloseHandle(serial_handle_);
    serial_handle_ = INVALID_HANDLE_VALUE;
  }
#else
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
#endif
  opened_.store(false);
}

void SerialTransport::ClearReceiveBuffer() {
#ifdef _WIN32
  if (serial_handle_ != INVALID_HANDLE_VALUE) {
    PurgeComm(serial_handle_, PURGE_RXCLEAR);
  }
#else
  if (serial_fd_ >= 0) {
    ioctl(serial_fd_, TCFLSH, TCIOFLUSH);
  }
#endif
  rx_buffer_.clear();
}

bool SerialTransport::ReceiveFrame(std::vector<uint8_t> &frame, int timeout_ms) {
  if (rx_buffer_.capacity() < 4096) {
    rx_buffer_.reserve(4096);
  }
  auto start = std::chrono::steady_clock::now();
  while (true) {
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start);
    if (elapsed.count() >= timeout_ms) {
      return false;
    }

    // A read may contain several control frames (ACK followed by query data).
    if (ControlProtocol::PopFrame(rx_buffer_, frame)) return true;
    uint8_t tmp[4096];
    int n = 0;
#ifdef _WIN32
    if (!opened_.load() || serial_handle_ == INVALID_HANDLE_VALUE) {
      return false;
    }
    DWORD bytes_read = 0;
    if (ReadFile(serial_handle_, tmp, sizeof(tmp), &bytes_read, NULL) && bytes_read > 0) {
      n = static_cast<int>(bytes_read);
    }
#else
    if (!opened_.load() || serial_fd_ < 0) {
      return false;
    }
    const ssize_t read_n = read(serial_fd_, tmp, sizeof(tmp));
    if (read_n > 0) {
      n = static_cast<int>(read_n);
    }
#endif

    if (n > 0) {
      rx_buffer_.insert(rx_buffer_.end(), tmp, tmp + n);
      if (ControlProtocol::PopFrame(rx_buffer_, frame)) {
        return true;
      }
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
}

bool SerialTransport::SendFrame(const std::vector<uint8_t> &frame) {
  if (!opened_.load()) {
    return false;
  }
#ifdef _WIN32
  if (serial_handle_ == INVALID_HANDLE_VALUE) {
    return false;
  }
  size_t sent = 0;
  while (sent < frame.size()) {
    DWORD bytes_written = 0;
    const DWORD chunk = static_cast<DWORD>(
      std::min(frame.size() - sent, static_cast<size_t>(0x7FFFFFFF)));
    if (!WriteFile(serial_handle_, frame.data() + sent, chunk, &bytes_written,
                   NULL)
        || bytes_written == 0) {
      return false;
    }
    sent += bytes_written;
  }
  return true;
#else
  if (serial_fd_ < 0) {
    return false;
  }
  size_t sent = 0;
  while (sent < frame.size()) {
    ssize_t n = write(serial_fd_, frame.data() + static_cast<long>(sent),
                      frame.size() - sent);
    if (n <= 0) {
      return false;
    }
    sent += static_cast<size_t>(n);
  }
  return true;
#endif
}

} // namespace tanway
