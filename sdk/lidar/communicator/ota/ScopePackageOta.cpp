#include "ScopePackageOta.h"

#include "PackageArchive.h"
#include "TcpScopeOta.h"
#include "common.h"
#include "utils.h"

#include <cctype>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fstream>
#include <thread>
#include <unistd.h>

namespace tanway {
namespace {

bool FileExists(const std::string &path) {
  std::ifstream in(path);
  return static_cast<bool>(in);
}

std::string Dirname(const std::string &path) {
  const auto slash = path.find_last_of('/');
  if (slash == std::string::npos) {
    return {};
  }
  return path.substr(0, slash);
}

// 调用方未指定时，优先用 SDK 自带的 config/upper_private.pem。
std::string ResolvePrivateKey(const std::string &given) {
  if (!given.empty()) {
    return given;
  }
  if (const char *env = std::getenv("TANWAY_OTA_PRIVATE_KEY")) {
    if (env[0] != '\0' && FileExists(env)) {
      return env;
    }
  }
#ifdef TW_SDK_CONFIG_DIR
  {
    const std::string bundled = std::string(TW_SDK_CONFIG_DIR) + "/upper_private.pem";
    if (FileExists(bundled)) {
      return bundled;
    }
  }
#endif
  Dl_info info{};
  if (dladdr(reinterpret_cast<void *>(&ResolvePrivateKey), &info) && info.dli_fname) {
    const std::string lib_dir = Dirname(info.dli_fname);
    const std::string installed = lib_dir + "/../config/upper_private.pem";
    if (FileExists(installed)) {
      return installed;
    }
  }
  char exe[4096] = {};
  const ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
  if (n > 0) {
    exe[n] = '\0';
    const std::string beside = Dirname(exe) + "/upper_private.pem";
    if (FileExists(beside)) {
      return beside;
    }
  }
  if (FileExists("upper_private.pem")) {
    return "upper_private.pem";
  }
  if (FileExists("config/upper_private.pem")) {
    return "config/upper_private.pem";
  }
  return "upper_private.pem";
}

bool EndsWithIgnoreCase(const std::string &path, const char *suffix) {
  const std::size_t n = std::strlen(suffix);
  if (path.size() < n) {
    return false;
  }
  for (std::size_t i = 0; i < n; ++i) {
    const unsigned char a = static_cast<unsigned char>(path[path.size() - n + i]);
    const unsigned char b = static_cast<unsigned char>(suffix[i]);
    if (std::tolower(a) != std::tolower(b)) {
      return false;
    }
  }
  return true;
}

bool IsTarGzPath(const std::string &path) {
  return EndsWithIgnoreCase(path, ".tar.gz") || EndsWithIgnoreCase(path, ".tgz");
}

std::function<void(int, const std::string &)> PrefixedProgress(
    const ScopePackageHooks &hooks, const std::string &prefix) {
  return [&hooks, prefix](int percent, const std::string &stage) {
    if (hooks.on_progress) {
      hooks.on_progress(percent, prefix + stage);
    }
  };
}

bool WaitIdentity(const ScopePackageHooks &hooks, ScopeOtaIdentity *id,
                  std::string *error) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    if (hooks.read_identity && hooks.read_identity(id) &&
        (id->device_type == 8 || id->device_type == 27)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  *error = "DIF not ready, cannot detect lidar type";
  return false;
}

}  // namespace

int RunScopePackageOta(const std::string &archive_path,
                       const std::string &private_key_path,
                       const ScopePackageHooks &hooks,
                       const std::string &extract_dir) {
  auto fail = [&](int code, const std::string &why) {
    UnifiedLog("TW_ERR", why);
    if (hooks.on_progress) {
      hooks.on_progress(0, why);
    }
    if (hooks.on_status) {
      hooks.on_status(code);
    }
    return code;
  };

  ScopeOtaIdentity id;
  std::string error;
  if (!WaitIdentity(hooks, &id, &error)) {
    return fail(ERR_DEVICE_RESPONSE, error);
  }

  std::string route_name;
  const ScopeOtaRoute route = DecideScopeOtaRoute(id, &route_name);
  if (route == ScopeOtaRoute::Unsupported) {
    return fail(ERR_VALIDATION_FAILED, route_name);
  }

  if (route == ScopeOtaRoute::Tw360Fpga) {
    if (!EndsWithIgnoreCase(archive_path, ".bin")) {
      return fail(ERR_FILE_NO_FOUND, "ScopeX2 firmware must be a bin file");
    }
    if (!hooks.start_fpga) {
      return fail(ERR_OPEN_FAILED, "FPGA updater is not available");
    }
    UnifiedLog("TW_INFO", std::string("ScopeX2 OTA bin ") + archive_path);
    const int code = hooks.start_fpga(archive_path);
    if (code < 0) {
      return fail(code, "FPGA firmware rejected");
    }
    return code;
  }

  if (!IsTarGzPath(archive_path)) {
    return fail(ERR_FILE_NO_FOUND, "Scope128S firmware must be a tar.gz package");
  }

  PackageArchive package;
  if (!package.Extract(archive_path, &error, extract_dir)) {
    return fail(ERR_FILE_NO_FOUND, error);
  }
  std::string mcu_path;
  std::string pspl_path;
  if (!package.FindBin("MCU", &mcu_path, &error) ||
      !package.FindBin("PS_V7.2", &pspl_path, &error)) {
    return fail(ERR_FILE_NO_FOUND, error);
  }
  if (pspl_path.empty()) {
    return fail(ERR_FILE_NO_FOUND, mcu_path.empty()
                                       ? "no PSPL or MCU firmware in package"
                                       : "package has MCU firmware only");
  }
  UnifiedLog("TW_INFO", std::string("Scope128S PLPS ") + pspl_path);
  if (!mcu_path.empty()) {
    UnifiedLog("TW_INFO", std::string("Scope128S MCU ") + mcu_path);
  }

  const std::string pem = ResolvePrivateKey(private_key_path);
  if (!mcu_path.empty()) {
    TcpScopeOtaOptions mcu_options;
    mcu_options.fixed_param_type = true;
    mcu_options.param_type = 0x10;
    mcu_options.mcu_reply = true;
    const int mcu_code = RunTcpScopeOta(mcu_path, hooks.lidar_ip, pem,
                                        PrefixedProgress(hooks, "MCU "), &error,
                                        mcu_options);
    if (mcu_code != UPDATE_SUCCESS) {
      return fail(mcu_code, error.empty() ? "MCU OTA failed" : error);
    }
  }

  const int code = RunTcpScopeOta(pspl_path, hooks.lidar_ip, pem,
                                  PrefixedProgress(hooks, mcu_path.empty() ? "" : "PLPS "),
                                  &error);
  if (code != UPDATE_SUCCESS) {
    return fail(code, error.empty() ? "PLPS OTA failed" : error);
  }
  if (hooks.on_status) {
    hooks.on_status(UPDATE_SUCCESS);
  }
  return UPDATE_SUCCESS;
}

}  // namespace tanway
