#pragma once

#include "ScopeOtaRoute.h"

#include <functional>
#include <string>

namespace tanway {

struct ScopePackageHooks {
  // DIF 尚未就绪时返回 false。
  std::function<bool(ScopeOtaIdentity *)> read_identity;
  std::function<int(const std::string &bin_path)> start_fpga;
  std::function<void(int code)> on_status;
  std::function<void(int percent, const std::string &stage)> on_progress;
  std::string lidar_ip;
};

// Scope128S 的 archive_path 为 tar.gz，包内可同时有 MCU 与 PLPS，或只有 PLPS。
// ScopeX2 的 archive_path 为 bin，不解压。
// private_key_path 为空时自行查找 upper_private.pem。
// extract_dir 为空时临时目录在压缩包旁边，否则在该目录下。返回前删除临时目录。
int RunScopePackageOta(const std::string &archive_path,
                       const std::string &private_key_path,
                       const ScopePackageHooks &hooks,
                       const std::string &extract_dir = "");

}  // namespace tanway
