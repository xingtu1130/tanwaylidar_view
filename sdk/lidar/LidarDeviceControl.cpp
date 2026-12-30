#include "LidarDevice.h"
#include "communicator/control/S360Communicator.h"
#include "SerialRingTypeConfig.h"
#ifndef _WIN32
#include "communicator/control/TW360Communicator.h"
#include "communicator/transport/UdpControlSocket.h"
#include "communicator/ota/ScopePackageOta.h"
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace tanway {

namespace {

bool ExtrinsicParamsMatchStored(const ExtrinsicParams &expected,
                                const ExtrinsicParams &read) {
  const auto pack = [](const ExtrinsicParams &p) {
    struct Stored {
      int16_t x, y, z, roll, pitch, yaw;
    } out{};
    out.x = static_cast<int16_t>(p.x * 100);
    out.y = static_cast<int16_t>(p.y * 100);
    out.z = static_cast<int16_t>(p.z * 100);
    out.roll = static_cast<int16_t>(NormalizeAngleDeg(p.roll) * 10);
    out.pitch = static_cast<int16_t>(NormalizeAngleDeg(p.pitch) * 10);
    out.yaw = static_cast<int16_t>(NormalizeAngleDeg(p.yaw) * 10);
    return out;
  };
  const auto e = pack(expected);
  const auto r = pack(read);
  return e.x == r.x && e.y == r.y && e.z == r.z && e.roll == r.roll && e.pitch == r.pitch && e.yaw == r.yaw;
}

S360Communicator::UpgradeOptions
ToS360UpgradeOptions(const UpgradeOptions &in) {
  S360Communicator::UpgradeOptions out;
  out.set_ota_mode_before_mainboard = in.set_ota_mode_before_mainboard;
  out.packet_size = in.packet_size;
  out.start_ack_timeout_ms = in.start_ack_timeout_ms;
  out.packet_ack_timeout_ms = in.packet_ack_timeout_ms;
  out.max_retries_start = in.max_retries_start;
  out.max_retries_packet = in.max_retries_packet;
  out.ota_ack_timeout_ms = in.ota_ack_timeout_ms;
  out.max_retries_ota = in.max_retries_ota;
  out.ota_eb_timeout_ms = in.ota_eb_timeout_ms;
  out.ota_retry_sleep_ms = in.ota_retry_sleep_ms;
  return out;
}

#ifndef _WIN32
FirmwareUpdateStatus
MapNetworkFirmwareStatus(TW360Communicator::FirmwareUpdateStatus status) {
  switch (status) {
  case TW360Communicator::UPDATE_SUCCESS:
    return UPDATE_SUCCESS;
  case TW360Communicator::UPDATE_IN_PROGRESS:
    return UPDATE_IN_PROGRESS;
  case TW360Communicator::ERR_FILE_NO_FOUND:
    return ERR_FILE_NO_FOUND;
  case TW360Communicator::ERR_VALIDATION_FAILED:
    return ERR_VALIDATION_FAILED;
  case TW360Communicator::ERR_OTA_MODE_FAILED:
    return ERR_SET_OTA_MODE_FAILED;
  case TW360Communicator::ERR_START_TRANSMISSION:
    return ERR_START_TRANSMISSION;
  case TW360Communicator::ERR_SENDING_DATA:
    return ERR_SENDING_DATA;
  case TW360Communicator::ERR_LIDAR_RESPONSE:
    return ERR_DEVICE_RESPONSE;
  case TW360Communicator::ERR_SENDING_DATA_MAINBOARD:
    return ERR_SENDING_DATA_MAINBOARD;
  case TW360Communicator::ERR_SENDING_DATA_DATABOARD:
    return ERR_SENDING_DATA_DATABOARD;
  default:
    return ERR_DEVICE_RESPONSE;
  }
}

template <typename T>
bool WaitForValue(int timeout_ms,
                  const std::function<void(std::function<void(T)>)> &start,
                  T &out) {
  auto done = std::make_shared<std::atomic<bool>>(false);
  auto promise = std::make_shared<std::promise<T>>();
  start([done, promise](T value) {
    if (!done->exchange(true)) {
      promise->set_value(std::move(value));
    }
  });
  auto future = promise->get_future();
  if (future.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready) {
    done->store(true);
    return false;
  }
  out = future.get();
  return true;
}
#endif
} // namespace

bool LidarDevice::SetLidarMode(LidarMode mode, int timeout_ms) {
  if (UsesS360ControlProtocol(_lidarType)) {
    if (!EnsureS360Communicator()) {
      return false;
    }
    if (mode == LidarMode::RESET) {
      BeginSerialReconfig();
    }
    return _s360Communicator->SetLidarMode(mode);
  }
  if (!UsesTw360ControlProtocol(_lidarType)) {
    return false;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return false;
  }
  bool ok = false;
  if (!WaitForValue<bool>(timeout_ms, [this, mode](std::function<void(bool)> cb) { _tw360Communicator->SetLidarMode(mode,
                                                                                                                      std::move(cb)); }, ok)) {
    UnifiedLog("TW_ERR", "SetLidarMode: network timeout");
    return false;
  }
  return ok;
#else
  (void)mode;
  (void)timeout_ms;
  UnifiedLog("TW_ERR", "SetLidarMode: network control plane not built on Windows");
  return false;
#endif
}

bool LidarDevice::SetLidarExtrinsic(const ExtrinsicParams &params,
                                    int timeout_ms) {
  if (UsesS360ControlProtocol(_lidarType)) {
    if (!EnsureS360Communicator()) {
      return false;
    }
    if (!_s360Communicator->SetLidarExtrinsic(params, timeout_ms, 1)) {
      ReportSerialReconfigTip("SetLidarExtrinsic: write ACK failed");
      return false;
    }
    BeginSerialReconfig();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    if (!_s360Communicator->SetLidarMode(LidarMode::RESET)) {
      ReportSerialReconfigTip("SetLidarExtrinsic: RESET failed");
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(11000));
    std::vector<uint8_t> work_params;
    if (!_s360Communicator->QueryLidarInfo(work_params, 2000, 20)) {
      ReportSerialReconfigTip(
        "SetLidarExtrinsic: QueryLidarInfo failed after RESET");
      return false;
    }
    ExtrinsicParams read_back;
    if (!ParseExtrinsicFromWorkParams(work_params, read_back)) {
      ReportSerialReconfigTip(
        "SetLidarExtrinsic: parse extrinsic from work params failed");
      return false;
    }
    if (!ExtrinsicParamsMatchStored(params, read_back)) {
      ReportSerialReconfigTip(
        "SetLidarExtrinsic: work params verify failed, extrinsic mismatch");
      return false;
    }
    UnifiedLog("TW_INFO",
               "SetLidarExtrinsic: success, x=" + std::to_string(params.x) + " y=" + std::to_string(params.y) + " z=" + std::to_string(params.z) + " roll=" + std::to_string(params.roll) + " pitch=" + std::to_string(params.pitch) + " yaw=" + std::to_string(params.yaw));
    return true;
  }
  if (_lidarType != LT_TW360) {
    return false;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return false;
  }
  bool ok = false;
  if (!WaitForValue<bool>(
        timeout_ms,
        [this, params](std::function<void(bool)> cb) {
          _tw360Communicator->SetLidarExtrinsic(params, std::move(cb));
        },
        ok)) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: network timeout");
    return false;
  }
  if (!ok) {
    return false;
  }
  UnifiedLog("TW_INFO",
             "SetLidarExtrinsic: success, x=" + std::to_string(params.x) + " y=" + std::to_string(params.y) + " z=" + std::to_string(params.z) + " roll=" + std::to_string(params.roll) + " pitch=" + std::to_string(params.pitch) + " yaw=" + std::to_string(params.yaw));
  return true;
#else
  (void)params;
  (void)timeout_ms;
  return false;
#endif
}

bool LidarDevice::QueryLidarExtrinsic(ExtrinsicParams &params, int timeout_ms) {
  params = ExtrinsicParams{};
  if (UsesS360ControlProtocol(_lidarType)) {
    if (!EnsureS360Communicator()) {
      return false;
    }
    std::vector<uint8_t> work_params;
    if (!_s360Communicator->QueryLidarInfo(work_params, timeout_ms, 1)) {
      return false;
    }
    return ParseExtrinsicFromWorkParams(work_params, params);
  }
  if (_lidarType != LT_TW360) {
    return false;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return false;
  }
  std::pair<bool, ExtrinsicParams> result{false, ExtrinsicParams{}};
  if (!WaitForValue<std::pair<bool, ExtrinsicParams>>(
        timeout_ms,
        [this](std::function<void(std::pair<bool, ExtrinsicParams>)> cb) {
          _tw360Communicator->QueryLidarExtrinsic(
            [cb](bool ok, ExtrinsicParams p) { cb({ok, p}); });
        },
        result)) {
    UnifiedLog("TW_ERR", "QueryLidarExtrinsic: network timeout");
    return false;
  }
  if (!result.first) {
    return false;
  }
  params = result.second;
  return true;
#else
  (void)timeout_ms;
  return false;
#endif
}

bool LidarDevice::SetLidarRingType(uint16_t ringType, int timeout_ms) {
  (void)timeout_ms;
  if (!UsesS360ControlProtocol(_lidarType)) {
    UnifiedLog("TW_ERR", "SetLidarRingType: S360 control protocol only");
    return false;
  }
  if (!EnsureS360Communicator()) {
    return false;
  }
  RingTypeParams ring_params;
  if (!SerialRingTypeConfig::Instance().GetRingTypeParams(_lidarType, ringType,
                                                          ring_params)) {
    ReportSerialReconfigTip("SetLidarRingType: invalid or unsupported ringType=" + std::to_string(ringType));
    return false;
  }
  if (!_s360Communicator->SetLidarRingType(static_cast<uint8_t>(ringType))) {
    ReportSerialReconfigTip("SetLidarRingType: SetSerialRingType failed, ringType=" + std::to_string(ringType));
    return false;
  }
  BeginSerialReconfig();
  if (!_s360Communicator->SetLidarMode(LidarMode::RESET)) {
    ReportSerialReconfigTip("SetLidarRingType: RESET failed after ring switch");
    return false;
  }
  UnifiedLog("TW_INFO", "SetLidarRingType: write and RESET done, ringType=" + std::to_string(ringType) + " (" + ring_params.label + ")");
  return true;
}

bool LidarDevice::QueryLidarInfo(std::vector<uint8_t> &out_data,
                                 int timeout_ms) {
  out_data.clear();
  if (UsesS360ControlProtocol(_lidarType)) {
    if (!EnsureS360Communicator()) {
      return false;
    }
    if (!_s360Communicator->QueryLidarInfo(out_data, timeout_ms, 1)) {
      return false;
    }
  } else if (_lidarType != LT_TW360) {
    return false;
  } else {
#ifndef _WIN32
    if (!EnsureTW360Communicator()) {
      return false;
    }
    std::pair<bool, std::vector<uint8_t>> result{false, {}};
    if (!WaitForValue<std::pair<bool, std::vector<uint8_t>>>(
          timeout_ms,
          [this](std::function<void(std::pair<bool, std::vector<uint8_t>>)> cb) {
            _tw360Communicator->QueryLidarInfo(
              [cb](bool ok, const std::vector<uint8_t> &data) {
                cb({ok, data});
              });
          },
          result)) {
      UnifiedLog("TW_ERR", "QueryLidarInfo: network timeout");
      return false;
    }
    if (!result.first) {
      return false;
    }
    out_data = std::move(result.second);
#else
    (void)timeout_ms;
    return false;
#endif
  }
#ifdef __linux__
  std::ostringstream oss;
  oss << std::hex << std::uppercase << std::setfill('0');
  for (size_t i = 0; i < out_data.size(); ++i) {
    if (i != 0) {
      oss << ' ';
    }
    oss << std::setw(2) << static_cast<int>(out_data[i]);
  }
  SPDLOG_INFO("QueryLidarInfo ({} bytes): {}", out_data.size(), oss.str());
#endif
  return true;
}

bool LidarDevice::SetLidarNetworkConfig(const NetworkConfig &cfg,
                                        int timeout_ms) {
  if (IsSerialLidarType(_lidarType)) {
    UnifiedLog("TW_ERR", "SetLidarNetworkConfig: network lidar only");
    return false;
  }
  if (!UsesTw360ControlProtocol(_lidarType)) {
    return false;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return false;
  }
  bool ok = false;
  if (!WaitForValue<bool>(
        timeout_ms,
        [this, cfg](std::function<void(bool)> cb) {
          _tw360Communicator->SetLidarNetworkConfig(cfg, std::move(cb));
        },
        ok)) {
    UnifiedLog("TW_ERR", "SetLidarNetworkConfig: network timeout");
    return false;
  }
  if (!ok) {
    return false;
  }
  UnifiedLog("TW_INFO",
             "SetLidarNetworkConfig: success, send_ip=" + cfg.send_ip + " gateway=" + cfg.gateway + " subnet_mask=" + cfg.subnet_mask + " local_ip=" + cfg.local_ip + " pcf_port=" + std::to_string(cfg.pcf_port) + " dif_port=" + std::to_string(cfg.dif_port) + " imu_port=" + std::to_string(cfg.imu_port) + " protocol_type=" + std::to_string(cfg.protocol_type));
  return true;
#else
  (void)cfg;
  (void)timeout_ms;
  return false;
#endif
}

bool LidarDevice::SetLidarRegister(const RegisterParam &param, int timeout_ms) {
  if (IsSerialLidarType(_lidarType)) {
    UnifiedLog("TW_ERR", "SetLidarRegister: network lidar only");
    return false;
  }
  if (_lidarType != LT_TW360) {
    return false;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return false;
  }
  bool ok = false;
  if (!WaitForValue<bool>(
        timeout_ms,
        [this, param](std::function<void(bool)> cb) {
          _tw360Communicator->SetLidarRegister(param, std::move(cb));
        },
        ok)) {
    UnifiedLog("TW_ERR", "SetLidarRegister: network timeout");
    return false;
  }
  if (!ok) {
    return false;
  }
  UnifiedLog("TW_INFO",
             "SetLidarRegister: success, address=" + std::to_string(param.address) + " value=" + std::to_string(param.value) + " value_size=" + std::to_string(param.value_size));
  return true;
#else
  (void)param;
  (void)timeout_ms;
  return false;
#endif
}

int LidarDevice::StartUpdateLidar(const std::string &path) {
  return StartUpdateLidar(path, UpgradeOptions{});
}

int LidarDevice::StartUpdateLidar(const std::string &path,
                                  const UpgradeOptions &options) {
  if (UsesS360ControlProtocol(_lidarType)) {
    if (!EnsureS360Communicator()) {
      return ERR_OPEN_FAILED;
    }
    BindSerialUpdateCallback();
    auto serial_opts = ToS360UpgradeOptions(options);

    const bool serial_s24 = _lidarType == LT_TW360S_24_serialPort_B;
    const int kMaxAttempts = IsS24BProtocol(_lidarType) ? 1 : 3;
    constexpr int kDifWaitMs = 10000;
    constexpr int kResetDifWaitMs = 15000;
    int last_error = ERR_DEVICE_RESPONSE;
    int dif_wait_ms = kDifWaitMs;
    _suppressSerialOtaFailureCallback.store(true);
    for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
      UnifiedLog("TW_INFO", "Serial OTA attempt " + std::to_string(attempt) + "/" + std::to_string(kMaxAttempts));

      bool dif_ready = serial_s24;
      if (!serial_s24) {
        const auto dif_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(dif_wait_ms);
        while (std::chrono::steady_clock::now() < dif_deadline) {
          if (QueryDIFInitStatus()) {
            dif_ready = true;
            break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      }
      if (!dif_ready) {
        UnifiedLog("TW_ERR", "Serial OTA: no DIF within " + std::to_string(dif_wait_ms / 1000) + "s");
        last_error = ERR_DEVICE_RESPONSE;
      } else {
        uint32_t main_hw = 0xFFFFFFFFu;
        uint32_t data_hw = 0xFFFFFFFFu;
        // S24 要通过查参数表的方式获取硬件版本号
        if (serial_s24) {
          if (!_s360Communicator->ReadDbHardwareVersionExtern(data_hw)) {
            data_hw = 0xFFFFFFFFu;
          } else {
            std::this_thread::sleep_for(std::chrono::seconds(1));
          }
          UnifiedLog("TW_INFO", "Serial OTA: DB hardware version from work params=" + std::to_string(data_hw));
        } else {
          QueryHardwareVersion(main_hw, data_hw);
          UnifiedLog("TW_INFO", "Serial OTA: DB hardware version from DIF=" + std::to_string(data_hw));
        }
        (void)main_hw;
        if (data_hw > 3) {
          UnifiedLog("TW_ERR", "Serial OTA: invalid DB hardware version " + std::to_string(data_hw));
          last_error = ERR_VALIDATION_FAILED;
          break;
        }
        serial_opts.db_hardware_version = data_hw;
        last_error = _s360Communicator->StartUpdateLidar(path, serial_opts);
        if (last_error == UPDATE_SUCCESS || last_error == UPDATE_IN_PROGRESS) {
          _suppressSerialOtaFailureCallback.store(false);
          return last_error;
        }
        if (last_error == ERR_VALIDATION_FAILED) {
          UnifiedLog("TW_ERR", "Serial OTA: firmware validation failed, code=" + std::to_string(last_error));
          break;
        }
        UnifiedLog("TW_ERR", "Serial OTA attempt " + std::to_string(attempt) + " failed, code=" + std::to_string(last_error));
      }

      if (attempt == kMaxAttempts) {
        break;
      }

      UnifiedLog("TW_INFO", "Serial OTA: RESET lidar and retry");
      dif_wait_ms = kResetDifWaitMs;
      if (!_s360Communicator->IsOpen() && !_s360Communicator->Reopen()) {
        UnifiedLog("TW_ERR", "Serial OTA: open serial failed before RESET");
        continue;
      }
      if (!_s360Communicator->SetLidarMode(LidarMode::RESET)) {
        UnifiedLog("TW_ERR", "Serial OTA: RESET ACK missed, still retry");
        continue;
      }

      // 解算线程退出后再清状态，避免与点云写入并发。
      UnifiedLog("TW_INFO", "Serial OTA: RESET ACK received, restart decode");
      Stop();
      BeginSerialReconfig();
      if (!Start(true)) {
        UnifiedLog("TW_ERR", "Serial OTA: restart decode failed after RESET");
        last_error = ERR_DEVICE_RESPONSE;
      }
    }
    _suppressSerialOtaFailureCallback.store(false);
    if (_updateCallback) {
      _updateCallback(static_cast<FirmwareUpdateStatus>(last_error));
    }
    return last_error;
  }
  if (_lidarType != LT_TW360) {
    return ERR_OPEN_FAILED;
  }
#ifndef _WIN32
  if (!EnsureTW360Communicator()) {
    return ERR_OPEN_FAILED;
  }
  BindNetworkUpdateCallback();
  const int status = _tw360Communicator->StartUpdateLidar(
    path, options.main_hardware_version, options.data_hardware_version);
  return static_cast<int>(MapNetworkFirmwareStatus(
    static_cast<TW360Communicator::FirmwareUpdateStatus>(status)));
#else
  (void)path;
  (void)options;
  return ERR_OPEN_FAILED;
#endif
}

int LidarDevice::StartUpdateLidarPackage(const std::string &archive_path,
                                          const std::string &private_key_path,
                                          const std::string &extract_dir) {
#ifndef _WIN32
  _scopePackageActive.store(true);
  _scopePackageProgress.store(0);
  {
    std::lock_guard<std::mutex> lock(_scopePackageMu);
    _scopePackageStatus = "Preparing";
  }

  ScopePackageHooks hooks;
  hooks.lidar_ip = _lidarIPOrPcapPath;
  hooks.read_identity = [this](ScopeOtaIdentity *id) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_diag_lastFrame.psVersion.empty()) {
      return false;
    }
    // OTA 分流用 DIF 原始字节，不用 32 位 deviceType 字段。
    id->device_type = _diag_lastFrame.privateData[11];
    id->ps_major = _diag_lastFrame.privateData[17];
    id->ps_minor = _diag_lastFrame.privateData[18];
    return true;
  };
  hooks.start_fpga = [this](const std::string &bin) {
    if (!EnsureTW360Communicator()) {
      return static_cast<int>(ERR_OPEN_FAILED);
    }
    BindNetworkUpdateCallback();
    _scopePackageActive.store(false);
    return _tw360Communicator->StartUpdateDataBoard(bin);
  };
  hooks.on_progress = [this](int percent, const std::string &stage) {
    _scopePackageProgress.store(percent);
    {
      std::lock_guard<std::mutex> lock(_scopePackageMu);
      _scopePackageStatus = stage;
    }
    // 回调里可能会再读状态，不能持有锁。
    if (_updateCallback && percent > 0 && percent < 100) {
      _updateCallback(UPDATE_IN_PROGRESS);
    }
  };
  hooks.on_status = [this](int code) {
    if (_updateCallback) {
      _updateCallback(static_cast<FirmwareUpdateStatus>(code));
    }
  };

  const int code = RunScopePackageOta(archive_path, private_key_path, hooks, extract_dir);
  _scopePackageActive.store(false);
  return code;
#else
  (void)archive_path;
  (void)private_key_path;
  (void)extract_dir;
  UnifiedLog("TW_ERR", "StartUpdateLidarPackage is Linux-only");
  return ERR_OPEN_FAILED;
#endif
}

int LidarDevice::GetUpdateProgress() const {
  if (_scopePackageActive.load()) {
    return _scopePackageProgress.load();
  }
  if (_s360Communicator) {
    return _s360Communicator->GetUpdateProgress();
  }
#ifndef _WIN32
  if (_tw360Communicator) {
    return _tw360Communicator->GetUpdateProgress();
  }
#endif
  return 0;
}

std::string LidarDevice::GetUpdateStatus() const {
  if (_scopePackageActive.load()) {
    std::lock_guard<std::mutex> lock(_scopePackageMu);
    return _scopePackageStatus;
  }
  if (_s360Communicator) {
    return _s360Communicator->GetUpdateStatus();
  }
#ifndef _WIN32
  if (_tw360Communicator) {
    const std::string network = _tw360Communicator->GetUpdateStatus();
    if (!network.empty() && network != "Idle") {
      return network;
    }
  }
#endif
  std::lock_guard<std::mutex> lock(_scopePackageMu);
  return _scopePackageStatus;
}

void LidarDevice::SetUpdateCallback(
  std::function<void(FirmwareUpdateStatus)> callback) {
  _updateCallback = std::move(callback);
  if (_s360Communicator) {
    BindSerialUpdateCallback();
  }
#ifndef _WIN32
  if (_tw360Communicator) {
    BindNetworkUpdateCallback();
  }
#endif
}

void LidarDevice::BindSerialUpdateCallback() {
  if (!_s360Communicator) {
    return;
  }
  _s360Communicator->SetUpdateCallback(
    [this](S360Communicator::FirmwareUpdateStatus status) {
      // 中间失败由复位重试处理，这里只透出进度和最终成功
      if (_suppressSerialOtaFailureCallback.load() && status != S360Communicator::UPDATE_IN_PROGRESS && status != S360Communicator::UPDATE_SUCCESS) {
        return;
      }
      if (_updateCallback) {
        _updateCallback(static_cast<FirmwareUpdateStatus>(status));
      }
    });
}

#ifndef _WIN32
bool LidarDevice::EnsureTW360Communicator() {
  if (_tw360Communicator) {
    return true;
  }
  if (_hostIPOrLidarIPForFilter.empty() || _lidarIPOrPcapPath.empty() || !isValidIp(_lidarIPOrPcapPath)) {
    UnifiedLog("TW_ERR", "EnsureTW360Communicator: invalid host/lidar IP");
    return false;
  }
  _tw360Communicator = TW360Communicator::Create(
    _hostIPOrLidarIPForFilter, kControlLidarPort,
    kControlLocalPort, _lidarIPOrPcapPath, 1, 0);
  if (!_tw360Communicator) {
    UnifiedLog("TW_ERR",
               "EnsureTW360Communicator: TW360Communicator::Create failed");
    return false;
  }
  BindNetworkUpdateCallback();
  return true;
}

void LidarDevice::BindNetworkUpdateCallback() {
  if (!_tw360Communicator) {
    return;
  }
  _tw360Communicator->SetUpdateCallback(
    [callback = _updateCallback](TW360Communicator::FirmwareUpdateStatus status) {
      if (callback) {
        callback(MapNetworkFirmwareStatus(status));
      }
    });
}
#endif

} // namespace tanway
