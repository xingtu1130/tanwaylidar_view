#include "SerialIoContext.h"

#include <algorithm>
#include <iostream>

#ifdef __linux__
#include <asm/termbits.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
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

} // namespace

SerialIoContext::~SerialIoContext() {
  Close();
}

bool SerialIoContext::Open(const std::string &port_path, int baud_rate) {
  Close();
  if (port_path.empty() || baud_rate <= 0) {
    return false;
  }

  port_path_ = port_path;
  baud_rate_ = baud_rate;

#ifdef _WIN32
  const std::string target = NormalizeWindowsComPort(port_path_);
  handle_ = CreateFileA(target.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL,
                        OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
  if (handle_ == INVALID_HANDLE_VALUE) {
    return false;
  }

  // Cap driver RX at 256KB (~680ms @ 3M baud) to limit stale-data latency after backpressure.
  if (!SetupComm(handle_, 256 * 1024, 256 * 1024)) {
    Close();
    return false;
  }

  DCB dcb = {0};
  dcb.DCBlength = sizeof(dcb);
  if (!GetCommState(handle_, &dcb)) {
    Close();
    return false;
  }
  dcb.BaudRate = static_cast<DWORD>(baud_rate_);
  dcb.ByteSize = 8;
  dcb.StopBits = ONESTOPBIT;
  dcb.Parity = NOPARITY;
  if (!SetCommState(handle_, &dcb)) {
    Close();
    return false;
  }

  COMMTIMEOUTS timeouts = {0};
  timeouts.ReadIntervalTimeout = 1;
  timeouts.ReadTotalTimeoutConstant = 1;
  timeouts.ReadTotalTimeoutMultiplier = 1;
  SetCommTimeouts(handle_, &timeouts);
#else
  fd_ = open(port_path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    perror("SerialIoContext::Open");
    return false;
  }

  struct termios2 tio2;
  if (ioctl(fd_, TCGETS2, &tio2) != 0) {
    perror("TCGETS2");
    Close();
    return false;
  }

  tio2.c_iflag &=
    ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
  tio2.c_oflag &= ~OPOST;
  tio2.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
  tio2.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
  tio2.c_cflag |= CS8 | CLOCAL | CREAD;
  tio2.c_cc[VMIN] = 0;
  tio2.c_cc[VTIME] = 1;
  tio2.c_cflag &= ~CBAUD;
  tio2.c_cflag |= BOTHER;
  tio2.c_ispeed = baud_rate_;
  tio2.c_ospeed = baud_rate_;

  if (ioctl(fd_, TCSETS2, &tio2) != 0) {
    perror("TCSETS2");
    Close();
    return false;
  }

  if (ioctl(fd_, TCFLSH, TCIOFLUSH) != 0) {
    perror("TCFLSH");
  }
#endif
  return true;
}

void SerialIoContext::Close() {
#ifdef _WIN32
  if (handle_ != INVALID_HANDLE_VALUE) {
    CloseHandle(handle_);
    handle_ = INVALID_HANDLE_VALUE;
  }
#else
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
#endif
}

bool SerialIoContext::IsOpen() const {
#ifdef _WIN32
  return handle_ != INVALID_HANDLE_VALUE;
#else
  return fd_ >= 0;
#endif
}

int SerialIoContext::Read(uint8_t *buf, int len) {
  if (!IsOpen() || len <= 0 || !buf) {
    return -1;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);

#ifdef _WIN32
  DWORD bytes_read = 0;
  if (!ReadFile(handle_, buf, static_cast<DWORD>(len), &bytes_read, NULL)) {
    return -1;
  }
  return static_cast<int>(bytes_read);
#else
  const int ret = read(fd_, buf, len);
  return (ret < 0) ? -1 : ret;
#endif
}

bool SerialIoContext::Write(const uint8_t *data, int len) {
  if (!IsOpen() || len <= 0 || !data) {
    return false;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);

#ifdef _WIN32
  int sent = 0;
  while (sent < len) {
    DWORD bytes_written = 0;
    const DWORD chunk = static_cast<DWORD>(
      std::min(len - sent, static_cast<int>(0x7FFFFFFF)));
    if (!WriteFile(handle_, data + sent, chunk, &bytes_written, NULL) || bytes_written == 0) {
      return false;
    }
    sent += static_cast<int>(bytes_written);
  }
  return true;
#else
  int sent = 0;
  while (sent < len) {
    const ssize_t ret =
      write(fd_, data + sent, static_cast<size_t>(len - sent));
    if (ret <= 0) {
      return false;
    }
    sent += static_cast<int>(ret);
  }
  return true;
#endif
}

int SerialIoContext::QueryDataPortPendingTtyRxBytes() const {
  if (!IsOpen()) {
    return -1;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);

#ifdef _WIN32
  COMSTAT stat{};
  DWORD errors = 0;
  if (!ClearCommError(handle_, &errors, &stat)) {
    return -1;
  }
  return static_cast<int>(stat.cbInQue);
#else
  int pending = 0;
  if (ioctl(fd_, FIONREAD, &pending) != 0) {
    return -1;
  }
  return pending;
#endif
}

void SerialIoContext::PurgeReceiveBuffer() {
  if (!IsOpen()) {
    return;
  }

  std::lock_guard<std::mutex> lock(io_mutex_);

#ifdef _WIN32
  PurgeComm(handle_, PURGE_RXCLEAR);
#else
  if (ioctl(fd_, TCFLSH, TCIFLUSH) != 0) {
    perror("TCFLSH RX");
  }
#endif
}

} // namespace tanway
