#pragma once

#include "ControlSession.h"
#include "communicator/ota/LidarOta.h"
#include "common.h"
#include "utils.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace tanway {

// S360 commands and parameter layout, shared by serial and Ethernet.
class S360Communicator {
public:
  using FirmwareUpdateStatus = S360Ota::FirmwareUpdateStatus;
  using UpgradeOptions = S360Ota::UpgradeOptions;

  static constexpr auto UPDATE_SUCCESS = S360Ota::UPDATE_SUCCESS;
  static constexpr auto UPDATE_IN_PROGRESS = S360Ota::UPDATE_IN_PROGRESS;
  static constexpr auto ERR_FILE_NO_FOUND = S360Ota::ERR_FILE_NO_FOUND;
  static constexpr auto ERR_VALIDATION_FAILED =
    S360Ota::ERR_VALIDATION_FAILED;
  static constexpr auto ERR_OPEN_SERIAL_FAILED =
    S360Ota::ERR_OPEN_SERIAL_FAILED;
  static constexpr auto ERR_SET_OTA_MODE_FAILED =
    S360Ota::ERR_SET_OTA_MODE_FAILED;
  static constexpr auto ERR_START_TRANSMISSION =
    S360Ota::ERR_START_TRANSMISSION;
  static constexpr auto ERR_SENDING_DATA = S360Ota::ERR_SENDING_DATA;
  static constexpr auto ERR_WAIT_ACK_TIMEOUT =
    S360Ota::ERR_WAIT_ACK_TIMEOUT;
  static constexpr auto ERR_DEVICE_RESPONSE =
    S360Ota::ERR_DEVICE_RESPONSE;
  static constexpr auto ERR_SENDING_DATA_MAINBOARD =
    S360Ota::ERR_SENDING_DATA_MAINBOARD;
  static constexpr auto ERR_SENDING_DATA_DATABOARD =
    S360Ota::ERR_SENDING_DATA_DATABOARD;

  static std::shared_ptr<S360Communicator> Create(std::unique_ptr<IControlTransport> transport);
  ~S360Communicator();

  bool Open();
  bool Reopen();
  void Close();
  bool IsOpen() const;

  int StartUpdateLidar(const std::string &path,
                       const UpgradeOptions &options);
  int StartUpdateLidar(const std::string &path);

  int GetUpdateProgress() const;
  std::string GetUpdateStatus() const;
  void SetUpdateCallback(std::function<void(FirmwareUpdateStatus)> callback);

  // 单次 2s，最多重试 4 次（首次另计，共 5 次，约 10s）
  bool SetLidarMode(LidarMode mode, int ack_timeout_ms = 2000,
                    int max_retries = 4);

  bool QueryLidarInfo(std::vector<uint8_t> &out_data, int timeout_ms = 2000,
                      int max_retries = 20);

  // 从工作参数表读取数据板硬件版本（BCD，偏移 79）。
  // timeout_ms 为单次尝试超时；固定再重试 2 次（共 3 次，默认约 15s）。
  bool ReadDbHardwareVersionExtern(uint32_t &db_hardware_version,
                                   int timeout_ms = 5000);

  bool SetLidarRingType(uint8_t ringType, int ack_timeout_ms = 5000,
                         int max_retries = 20);

  bool SetLidarExtrinsic(const ExtrinsicParams &params,
                         int ack_timeout_ms = 5000, int max_retries = 20);

private:
  explicit S360Communicator(std::unique_ptr<IControlTransport> transport);

  ControlSession session_;
  std::unique_ptr<S360Ota> ota_;
};

} // namespace tanway
