#pragma once

#include <cstdint>
#include <string>

namespace tanway {

// DIF data[11] 决定协议；PS 次版本只用于 type=8 的白名单。
enum class ScopeOtaRoute {
  Unsupported = 0,
  TcpScope128S,  // data[11]==8 且 PS 7.2.x
  Tw360Fpga,     // data[11]==27
};

struct ScopeOtaIdentity {
  uint8_t device_type = 0;  // DIF byte 11
  int ps_major = -1;
  int ps_minor = -1;
};

inline ScopeOtaRoute DecideScopeOtaRoute(const ScopeOtaIdentity &id,
                                         std::string *reason) {
  if (id.device_type == 27) {
    if (reason) {
      *reason = "ScopeX2";
    }
    return ScopeOtaRoute::Tw360Fpga;
  }
  if (id.device_type == 8) {
    // 7.0.x / 7.1.x 解算可走 128S，本期 OTA 只放行 7.2.x。
    if (id.ps_major == 7 && id.ps_minor == 2) {
      if (reason) {
        *reason = "Scope128S";
      }
      return ScopeOtaRoute::TcpScope128S;
    }
    if (reason) {
      *reason = "device type 8 is not PS 7.2.x, OTA is not supported";
    }
    return ScopeOtaRoute::Unsupported;
  }
  if (reason) {
    *reason = "unsupported DIF device type " + std::to_string(id.device_type);
  }
  return ScopeOtaRoute::Unsupported;
}

}  // namespace tanway
