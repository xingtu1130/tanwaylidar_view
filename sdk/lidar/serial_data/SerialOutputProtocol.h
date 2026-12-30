#pragma once

#include "SerialProtocolConstants.h"

#include <cstdint>

namespace tanway {

// 串口输出拓扑；由 SetSerialDualPortFlag 显式声明（false→Platform，true→Mixed）。
enum class SerialOutputProtocol : uint8_t {
  Platform = 0,
  Mixed = 1,
  SinglePort = 2,
  Unknown = 0xFF,
};

inline const char *SerialOutputProtocolName(SerialOutputProtocol protocol) {
  switch (protocol) {
  case SerialOutputProtocol::Platform:
    return "Platform";
  case SerialOutputProtocol::Mixed:
    return "Mixed";
  case SerialOutputProtocol::SinglePort:
    return "SinglePort";
  default:
    return "Unknown";
  }
}

} // namespace tanway
