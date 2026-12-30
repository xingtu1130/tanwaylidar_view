#pragma once

// NetworkOta and the legacy SerialOta type alias.
// The OTA variants share the control session and retain their firmware workflows.

#include "common.h"
#include "utils.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace tanway {

class TW360Communicator;
class ControlSession;

class NetworkOta {
public:
  enum FirmwareUpdateStatus {
    UPDATE_SUCCESS = 0,
    UPDATE_IN_PROGRESS = 1,
    ERR_FILE_NO_FOUND = -1,
    ERR_VALIDATION_FAILED = -2,
    ERR_OTA_MODE_FAILED = -3,
    ERR_START_TRANSMISSION = -4,
    ERR_SENDING_DATA = -5,
    ERR_LIDAR_RESPONSE = -6,
    ERR_SENDING_DATA_MAINBOARD = -7,
    ERR_SENDING_DATA_DATABOARD = -8
  };

  enum class UpgradeStatus { IDLE,
                             IN_PROGRESS,
                             COMPLETED };

  explicit NetworkOta(TW360Communicator &channel);

  int Start(const std::string &path, uint32_t ps_hardware_version,
            uint32_t pl_hardware_version,
            std::function<void(LidarMode, std::function<void(bool)>)> set_mode);
  // 只升数据板/FPGA（0xD3）。不改变 Start() 的主板+数据板流程。
  int StartPlOnly(const std::string &path, uint32_t pl_hardware_version,
                  std::function<void(LidarMode, std::function<void(bool)>)> set_mode);
  int GetProgress() const;
  std::string GetStatus() const;
  void SetCallback(std::function<void(FirmwareUpdateStatus)> callback);
  bool Upgrading() const {
    return upgrading_.load();
  }

private:
  struct SendContext {
    size_t current_packet = 1;
    size_t total_packets = 0;
    std::vector<uint8_t> data;
    uint8_t subCmd = 0;
    uint8_t cmdParam = 0;
    const size_t packet_size = 128;
    bool is_ps = true;
    bool is_start_frame_sent = false;
    int last_logged_bucket = -1;
  };

  void SendFirmwareWithProgress(const std::vector<uint8_t> &data, uint8_t cmd,
                                uint8_t cmdParam, bool is_ps,
                                std::function<void(bool)> callback);
  void SendFirstDataPacket(
    std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
    const std::function<void(FirmwareUpdateStatus)> &handle_error);
  void PrepareAndSendPacket(
    std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
    const std::function<void(FirmwareUpdateStatus)> &handle_error);
  uint32_t CalculateTotalPackets(const std::vector<uint8_t> &data) const {
    const uint32_t packet_size = 128;
    return static_cast<uint32_t>((data.size() + packet_size - 1) / packet_size);
  }

  TW360Communicator &channel_;
  struct {
    uint32_t total_packets = 0;
    uint32_t sent_packets = 0;
    bool is_ps_phase = true;
  } progress_;
  UpgradeStatus upgrade_status_ = UpgradeStatus::IDLE;
  std::function<void(FirmwareUpdateStatus)> update_callback_;
  std::atomic<bool> upgrading_{false};
};

class S360Ota {
public:
  enum FirmwareUpdateStatus {
    UPDATE_SUCCESS = 0,
    UPDATE_IN_PROGRESS = 1,
    ERR_FILE_NO_FOUND = -1,
    ERR_VALIDATION_FAILED = -2,
    ERR_OPEN_SERIAL_FAILED = -3,
    ERR_SET_OTA_MODE_FAILED = -4,
    ERR_START_TRANSMISSION = -5,
    ERR_SENDING_DATA = -6,
    ERR_WAIT_ACK_TIMEOUT = -7,
    ERR_DEVICE_RESPONSE = -8,
    ERR_SENDING_DATA_MAINBOARD = -9,
    ERR_SENDING_DATA_DATABOARD = -10,
  };

  struct UpgradeOptions {
    bool set_ota_mode_before_mainboard = true;
    uint32_t packet_size = 256;
    int start_ack_timeout_ms = 5000;
    int packet_ack_timeout_ms = 1000;
    int packet_ack_timeout_last_ms = 1000;
    int max_retries_start = 20;
    int max_retries_packet = 10;
    int ota_mode_switch_wait_ms = 2000;
    int ota_ack_timeout_ms = 3000;  // 数据帧等待 ACK 超时(毫秒)
    int max_retries_ota = 3;        // OTA 最大重发次数（超时/0xEB/0xE3/0xE7/0xE8/0xB1）
    int ota_eb_timeout_ms = 10000;  // 保留字段，EB 已按超时重发处理
    int ota_retry_sleep_ms = 500;   // 超时/EB/E3 等重发前等待(毫秒)
    // 数据板硬件版本（0~3），用于选 ST/GD 固件。
    // 串口 S24 从工作参数表读取，S360 与 S24-ETH 从 DIF 读取。
    // 0xFFFFFFFF 表示尚未读到，OTA 入口会直接失败，避免把未查询当成版本 0。
    uint32_t db_hardware_version = 0xFFFFFFFFu;
  };

  explicit S360Ota(ControlSession &channel);

  int Start(const std::string &path, const UpgradeOptions &options);
  int GetProgress() const;
  std::string GetStatus() const;
  void SetCallback(std::function<void(FirmwareUpdateStatus)> callback);
  bool Upgrading() const {
    return upgrading_.load();
  }

private:
  enum class UpgradeStatus { IDLE,
                             IN_PROGRESS,
                             COMPLETED };
  bool DoUpgrade(const std::vector<uint8_t> &data, uint8_t sub_cmd,
                 const UpgradeOptions &options);
  bool SetOtaModeIfNeeded(const UpgradeOptions &options);
  bool PrepareFirmwareData(const std::string &path, BinFileData &bin_data,
                           uint32_t db_hardware_version);
  uint32_t NormalizePacketSize(uint32_t packet_size) const;
  uint32_t CalculateTotalPackets(size_t data_size, uint32_t packet_size) const;

  ControlSession &session_;
  struct {
    uint32_t total_packets = 0;
    uint32_t sent_packets = 0;
    bool is_ps_phase = true;
  } progress_;
  std::atomic<bool> upgrading_{false};
  int last_callback_progress_ = -1;
  UpgradeStatus upgrade_status_ = UpgradeStatus::IDLE;
  std::function<void(FirmwareUpdateStatus)> update_callback_;
};

using SerialOta = S360Ota;

} // namespace tanway
