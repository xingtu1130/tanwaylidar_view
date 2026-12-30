#include "LidarOta.h"

#include "communicator/control/ControlProtocol.h"
#include "communicator/control/ControlSession.h"
#include "communicator/control/TW360Communicator.h"
#include "spdlogger_init.h"
#include "utils.h"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

namespace tanway {

namespace {

const char *OtaBoardLabel(uint8_t sub_cmd) {
  switch (sub_cmd) {
  case 0xD3:
    return "DataBoard";
  case 0xD7:
    return "MainBoard";
  default:
    return "UnknownBoard";
  }
}

void OtaStepLog(const std::string &step) {
  UnifiedLog("TW_INFO", std::string("[S360] ") + step);
}

void OtaStepLogError(const std::string &step) {
  UnifiedLog("TW_ERR", std::string("[S360] ") + step);
}

} // namespace

S360Ota::S360Ota(ControlSession &channel) :
  session_(channel) {
}

void S360Ota::SetCallback(std::function<void(FirmwareUpdateStatus)> callback) {
  update_callback_ = std::move(callback);
}

int S360Ota::GetProgress() const {
  if (progress_.total_packets == 0) {
    return 0;
  }
  return static_cast<int>((progress_.sent_packets * 100) / progress_.total_packets);
}

std::string S360Ota::GetStatus() const {
  switch (upgrade_status_) {
  case UpgradeStatus::IDLE:
    return "Idle";
  case UpgradeStatus::IN_PROGRESS:
    return progress_.is_ps_phase ? "Updating MainBoard" : "Updating DataBoard";
  case UpgradeStatus::COMPLETED:
    return "Completed";
  default:
    return "Unknown";
  }
}

uint32_t S360Ota::CalculateTotalPackets(size_t data_size,
                                          uint32_t packet_size) const {
  return static_cast<uint32_t>((data_size + packet_size - 1) / packet_size);
}

uint32_t S360Ota::NormalizePacketSize(uint32_t packet_size) const {
  if (packet_size == 128 || packet_size == 256 || packet_size == 1024) {
    return packet_size;
  }
  return 256;
}

bool S360Ota::PrepareFirmwareData(const std::string &path,
                                    BinFileData &bin_data,
                                    uint32_t db_hardware_version) {
  std::ifstream check(path, std::ios::binary);
  if (!check.good()) {
    UnifiedLog("TW_ERR", "BIN file not found: " + path);
    return false;
  }

  OtaStepLog("  -> combined BIN, DB hardware version=" + std::to_string(db_hardware_version));
  OtaStepLog("  -> validating combined BIN file...");
  if (!ValidateSerialOtaCombinedBinFile(path, bin_data, db_hardware_version)) {
    UnifiedLog("TW_ERR", "Serial OTA combined BIN validation failed");
    return false;
  }
  OtaStepLog("  -> combined BIN validated, MB=" + std::to_string(bin_data.ps_data.size()) + " bytes, DB=" + std::to_string(bin_data.pl_data.size()) + " bytes");
  return true;
}

bool S360Ota::SetOtaModeIfNeeded(const UpgradeOptions &options) {
  if (!options.set_ota_mode_before_mainboard) {
    OtaStepLog("  -> skip OTA mode switch (disabled in options)");
    return true;
  }
  OtaStepLog("  -> send OTA mode command, timeout=" + std::to_string(options.start_ack_timeout_ms) + "ms, max_retries=" + std::to_string(options.max_retries_start));
  auto mode_frame =
    ControlProtocol::BuildRequestFrame(0xA0, 0x51, 0x04, 0x05);
  if (!session_.SendAndWaitForAck(mode_frame, options.start_ack_timeout_ms,
                                  options.max_retries_start)) {
    return false;
  }
  if (options.ota_mode_switch_wait_ms > 0) {
    OtaStepLog("  -> OTA mode ACK OK, wait " + std::to_string(options.ota_mode_switch_wait_ms) + "ms...");
    std::this_thread::sleep_for(
      std::chrono::milliseconds(options.ota_mode_switch_wait_ms));
  }
  return true;
}

bool S360Ota::DoUpgrade(const std::vector<uint8_t> &data, uint8_t sub_cmd,
                          const UpgradeOptions &options) {
  if (data.empty()) {
    OtaStepLogError(std::string("DoUpgrade failed: empty firmware data for ") + OtaBoardLabel(sub_cmd));
    return false;
  }

  const bool is_ota = ControlProtocol::IsOtaWriteSubCmd(sub_cmd);
  const uint32_t packet_size = NormalizePacketSize(options.packet_size);
  const uint32_t total_packets =
    CalculateTotalPackets(data.size(), packet_size);

  std::ostringstream sub_cmd_hex;
  sub_cmd_hex << std::hex << std::uppercase << static_cast<int>(sub_cmd);
  OtaStepLog(std::string("Sending start frame... for ") + OtaBoardLabel(sub_cmd) + ", size=" + std::to_string(data.size()) + " bytes, packets=" + std::to_string(total_packets) + ", subCmd=0x" + sub_cmd_hex.str());

  auto start_frame =
    ControlProtocol::BuildRequestFrame(0xA4, sub_cmd, 0x00, 0x00);
  // 主板起始帧 10s；数据板起始帧用 ota_ack_timeout_ms（默认 3s）
  const int start_timeout = (sub_cmd == 0xD7) ? 10000 : (is_ota ? options.ota_ack_timeout_ms : options.start_ack_timeout_ms);
  const int start_retries =
    is_ota ? options.max_retries_ota : options.max_retries_start;
  if (!session_.SendAndWaitForAck(start_frame, start_timeout, start_retries,
                                  sub_cmd)) {
    OtaStepLogError("Start frame ACK failed for " + std::string(OtaBoardLabel(sub_cmd)));
    return false;
  }
  OtaStepLog("Start frame ACK received, begin data transmission");

  uint32_t last_logged_percent = 0;
  last_callback_progress_ = -1;
  for (uint32_t pkg = 1; pkg <= total_packets; ++pkg) {
    const size_t offset = static_cast<size_t>(pkg - 1) * packet_size;
    const size_t size =
      std::min(static_cast<size_t>(packet_size), data.size() - offset);
    std::vector<uint8_t> payload(data.begin() + static_cast<long>(offset),
                                 data.begin() + static_cast<long>(offset + size));

    auto frame = ControlProtocol::BuildDataFrame(
      payload, sub_cmd, 0x00, pkg, total_packets, packet_size);
    int timeout = is_ota ? options.ota_ack_timeout_ms : ((pkg == total_packets) ? options.packet_ack_timeout_last_ms : options.packet_ack_timeout_ms);
    int retries = is_ota ? options.max_retries_ota : ((pkg == total_packets) ? std::max(options.max_retries_packet, 25) : options.max_retries_packet);
    if (!is_ota && pkg == total_packets && timeout < 10000) {
      timeout = 10000;
    }
    if (!session_.SendAndWaitForAck(frame, timeout, retries, sub_cmd)) {
      OtaStepLogError("Data packet ACK failed, pkg=" + std::to_string(pkg) + "/" + std::to_string(total_packets));
      return false;
    }

    progress_.sent_packets++;
    const uint32_t percent =
      total_packets == 0 ? 100U : (pkg * 100U) / total_packets;
    if (pkg == 1 || pkg == total_packets || percent >= last_logged_percent + 10) {
      OtaStepLog("  -> " + std::string(OtaBoardLabel(sub_cmd)) + " progress: " + std::to_string(pkg) + "/" + std::to_string(total_packets) + " (" + std::to_string(percent) + "%)");
      last_logged_percent = percent;
    }
    if (update_callback_) {
      const int progress = GetProgress();
      if (progress != last_callback_progress_) {
        last_callback_progress_ = progress;
        update_callback_(UPDATE_IN_PROGRESS);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  OtaStepLog("  -> " + std::string(OtaBoardLabel(sub_cmd)) + " all data packets sent (" + std::to_string(total_packets) + ")");
  return true;
}

int S360Ota::Start(const std::string &path, const UpgradeOptions &options) {
  auto transaction = session_.BeginTransaction();
  if (options.db_hardware_version == 0xFFFFFFFFu) {
    OtaStepLogError("DB hardware version is required before OTA");
    return ERR_VALIDATION_FAILED;
  }
  if (options.db_hardware_version > 3) {
    OtaStepLogError("Unsupported DB hardware version: " +
                    std::to_string(options.db_hardware_version));
    return ERR_VALIDATION_FAILED;
  }

  if (upgrading_.load()) {
    OtaStepLogError("Another upgrade is in progress!");
    return ERR_DEVICE_RESPONSE;
  }

  OtaStepLog(std::string("Step 1: start OTA (MB->DB), firmware=") + path);

  progress_ = {0, 0, true};
  upgrade_status_ = UpgradeStatus::IN_PROGRESS;
  last_callback_progress_ = -1;

  session_.SetOtaAckPolicy(options.ota_retry_sleep_ms, options.ota_eb_timeout_ms);

  OtaStepLog("Step 2: prepare firmware (validate BIN)...");
  BinFileData bin_data;
  if (!PrepareFirmwareData(path, bin_data, options.db_hardware_version)) {
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("BIN file validation failed!");
    return ERR_VALIDATION_FAILED;
  }

  if (!session_.Open()) {
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("Open control transport failed");
    return ERR_OPEN_SERIAL_FAILED;
  }

  if (upgrading_.exchange(true)) {
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("Another upgrade is in progress!");
    return ERR_DEVICE_RESPONSE;
  }

  const uint32_t pkt = NormalizePacketSize(options.packet_size);
  if (bin_data.ps_data.empty() || bin_data.pl_data.empty()) {
    upgrading_.store(false);
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError(
      "BIN file validation failed! combined firmware must include "
      "mainboard and databoard");
    return ERR_VALIDATION_FAILED;
  }

  progress_.total_packets =
    CalculateTotalPackets(bin_data.ps_data.size(), pkt) + CalculateTotalPackets(bin_data.pl_data.size(), pkt);
  progress_.sent_packets = 0;

  OtaStepLog("Step 3: firmware ready, MB=" + std::to_string(bin_data.ps_data.size()) + " bytes, DB=" + std::to_string(bin_data.pl_data.size()) + " bytes, total_packets=" + std::to_string(progress_.total_packets) + ", packet_size=" + std::to_string(pkt));

  session_.FlushRxBuffer();
  OtaStepLog("Step 4: switch lidar to OTA mode...");
  if (!SetOtaModeIfNeeded(options)) {
    upgrading_.store(false);
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("Set OTA mode failed");
    if (update_callback_) {
      update_callback_(ERR_SET_OTA_MODE_FAILED);
    }
    return ERR_SET_OTA_MODE_FAILED;
  }
  OtaStepLog("Step 4 done: OTA mode set");

  progress_.is_ps_phase = true;
  session_.FlushRxBuffer();
  OtaStepLog("Step 5: upgrade mainboard firmware...");
  if (!DoUpgrade(bin_data.ps_data, 0xD7, options)) {
    upgrading_.store(false);
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("Mainboard firmware transfer failed");
    if (update_callback_) {
      update_callback_(ERR_SENDING_DATA_MAINBOARD);
    }
    return ERR_SENDING_DATA_MAINBOARD;
  }
  OtaStepLog("Step 5 done: mainboard firmware transfer completed");

  progress_.is_ps_phase = false;
  session_.FlushRxBuffer();
  OtaStepLog("Step 6: upgrade databoard firmware...");
  if (!DoUpgrade(bin_data.pl_data, 0xD3, options)) {
    upgrading_.store(false);
    upgrade_status_ = UpgradeStatus::IDLE;
    OtaStepLogError("Databoard firmware transfer failed");
    if (update_callback_) {
      update_callback_(ERR_SENDING_DATA_DATABOARD);
    }
    return ERR_SENDING_DATA_DATABOARD;
  }
  OtaStepLog("Step 6 done: databoard firmware transfer completed");

  session_.FlushRxBuffer();
  OtaStepLog("Step 7: send RESET...");
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  auto reset_frame =
    ControlProtocol::BuildRequestFrame(0xA0, 0x51, 0x01, 0x00);
  if (!session_.SendAndWaitForAck(reset_frame, options.start_ack_timeout_ms,
                                  options.max_retries_start)) {
    OtaStepLogError("RESET after OTA failed");
  } else {
    OtaStepLog("Step 7 done: RESET acknowledged");
  }

  upgrade_status_ = UpgradeStatus::COMPLETED;
  upgrading_.store(false);
  OtaStepLog(std::string("[STATUS] Update completed! Current status: ") + GetStatus());
  if (update_callback_) {
    update_callback_(UPDATE_SUCCESS);
  }
  return UPDATE_SUCCESS;
}

NetworkOta::NetworkOta(TW360Communicator &channel) :
  channel_(channel) {
}

void NetworkOta::SetCallback(std::function<void(FirmwareUpdateStatus)> callback) {
  update_callback_ = std::move(callback);
}

int NetworkOta::GetProgress() const {
  if (progress_.total_packets == 0) {
    return 0;
  }
  return static_cast<int>((progress_.sent_packets * 100) / progress_.total_packets);
}

std::string NetworkOta::GetStatus() const {
  switch (upgrade_status_) {
  case UpgradeStatus::IDLE:
    return "Idle";
  case UpgradeStatus::IN_PROGRESS:
    return progress_.is_ps_phase ? "Updating MainBoard" : "Updating DataBoard";
  case UpgradeStatus::COMPLETED:
    return "Completed";
  default:
    return "Unknown";
  }
}

int NetworkOta::Start(
  const std::string &path, uint32_t ps_hardware_version,
  uint32_t pl_hardware_version,
  std::function<void(LidarMode, std::function<void(bool)>)> set_mode) {
  if (upgrading_.exchange(true)) {
    UnifiedLog("TW_ERR", std::string("Another upgrade is in progress!"));
    return -1;
  }
  progress_ = {0, 0, true};
  upgrade_status_ = UpgradeStatus::IN_PROGRESS;

  BinFileData bin_data;
  if (!ValidateBinFile(path, bin_data, ps_hardware_version,
                       pl_hardware_version)) {
    upgrading_ = false;
    upgrade_status_ = UpgradeStatus::IDLE;
    std::ifstream testFile(path, std::ios::binary);
    if (!testFile) {
      UnifiedLog("TW_ERR", std::string("BIN file not found: ") + path);
      return FirmwareUpdateStatus::ERR_FILE_NO_FOUND;
    }
    UnifiedLog("TW_ERR", std::string("BIN file validation failed!"));
    return FirmwareUpdateStatus::ERR_VALIDATION_FAILED;
  }

  progress_.total_packets = CalculateTotalPackets(bin_data.ps_data) + CalculateTotalPackets(bin_data.pl_data);
  set_mode(LidarMode::OTA_MODE, [this, bin_data](bool success) {
    if (!success) {
      upgrading_ = false;
      upgrade_status_ = UpgradeStatus::IDLE;
      if (update_callback_) {
        update_callback_(FirmwareUpdateStatus::ERR_OTA_MODE_FAILED);
      }
      return;
    }
    std::cout << "Lidar mode set to " << LidarMode::OTA_MODE
              << " successfully!" << std::endl;
    std::cout << "[INFO] Waiting for 25 seconds while LiDAR resets..."
              << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(25));
    progress_.sent_packets = 0;
    SendFirmwareWithProgress(
      bin_data.ps_data, 0xD7, 0x00, true, [this, bin_data](bool success) {
        if (!success) {
          upgrading_ = false;
          upgrade_status_ = UpgradeStatus::IDLE;
          if (update_callback_) {
            update_callback_(
              FirmwareUpdateStatus::ERR_SENDING_DATA_MAINBOARD);
          }
          return;
        }

        upgrade_status_ = UpgradeStatus::IN_PROGRESS;
        progress_.sent_packets = CalculateTotalPackets(bin_data.ps_data);
        SendFirmwareWithProgress(
          bin_data.pl_data, 0xD3, 0x00, false, [this](bool success) {
            upgrading_ = false;
            upgrade_status_ = UpgradeStatus::COMPLETED;
            progress_.is_ps_phase = false;
            if (update_callback_) {
              update_callback_(
                success ? FirmwareUpdateStatus::UPDATE_SUCCESS : FirmwareUpdateStatus::ERR_SENDING_DATA_DATABOARD);
            }

            if (success) {
              auto reset_frame = ControlProtocol::BuildRequestFrame(
                0xA0, 0x51, 0x01, 0x00);
              auto reset_callback = [](bool reset_success) {
                if (reset_success) {
                  std::cout << "Lidar restart command acknowledged."
                            << std::endl;
                } else {
                  std::cerr << "Lidar restart command failed." << std::endl;
                }
              };
              channel_.SendAndWaitForAckAsync(
                reset_frame, reset_callback, "RestartLidar",
                TW360Communicator::RETRY_INTERVAL_MS_REQUEST,
                TW360Communicator::MAX_RETRIES_REQUEST);
            }
          });
      });
  });

  return 0;
}

int NetworkOta::StartPlOnly(
  const std::string &path, uint32_t pl_hardware_version,
  std::function<void(LidarMode, std::function<void(bool)>)> set_mode) {
  if (upgrading_.exchange(true)) {
    UnifiedLog("TW_ERR", std::string("Another upgrade is in progress!"));
    return -1;
  }
  progress_ = {0, 0, false};
  upgrade_status_ = UpgradeStatus::IN_PROGRESS;

  BinFileData bin_data;
  // 头布局与 TW360 相同，但不要求 PS 段。只把 PL/FPGA 发出去。
  if (!ValidateBinFile(path, bin_data, 0, pl_hardware_version, false) ||
      bin_data.pl_data.empty()) {
    upgrading_ = false;
    upgrade_status_ = UpgradeStatus::IDLE;
    std::ifstream testFile(path, std::ios::binary);
    if (!testFile) {
      UnifiedLog("TW_ERR", std::string("BIN file not found: ") + path);
      return FirmwareUpdateStatus::ERR_FILE_NO_FOUND;
    }
    UnifiedLog("TW_ERR", std::string("PL/FPGA BIN validation failed"));
    return FirmwareUpdateStatus::ERR_VALIDATION_FAILED;
  }

  progress_.total_packets = CalculateTotalPackets(bin_data.pl_data);
  set_mode(LidarMode::OTA_MODE, [this, bin_data](bool success) {
    if (!success) {
      upgrading_ = false;
      upgrade_status_ = UpgradeStatus::IDLE;
      if (update_callback_) {
        update_callback_(FirmwareUpdateStatus::ERR_OTA_MODE_FAILED);
      }
      return;
    }
    std::this_thread::sleep_for(std::chrono::seconds(3));
    progress_.sent_packets = 0;
    SendFirmwareWithProgress(
      bin_data.pl_data, 0xD3, 0x00, false, [this](bool ok) {
        upgrading_ = false;
        upgrade_status_ = ok ? UpgradeStatus::COMPLETED : UpgradeStatus::IDLE;
        progress_.is_ps_phase = false;
        if (update_callback_) {
          update_callback_(ok ? FirmwareUpdateStatus::UPDATE_SUCCESS
                              : FirmwareUpdateStatus::ERR_SENDING_DATA_DATABOARD);
        }
        if (!ok) {
          return;
        }
        auto reset_frame =
          ControlProtocol::BuildRequestFrame(0xA0, 0x51, 0x01, 0x00);
        channel_.SendAndWaitForAckAsync(
          reset_frame, [](bool) {}, "RestartLidar",
          TW360Communicator::RETRY_INTERVAL_MS_REQUEST,
          TW360Communicator::MAX_RETRIES_REQUEST);
      });
  });
  return 0;
}

void NetworkOta::SendFirmwareWithProgress(const std::vector<uint8_t> &data,
                                          uint8_t subCmd, uint8_t cmdParam,
                                          bool is_ps,
                                          std::function<void(bool)> callback) {
  auto ctx = std::make_shared<SendContext>();
  ctx->data = data;
  ctx->subCmd = subCmd;
  ctx->cmdParam = cmdParam;
  ctx->is_ps = is_ps;
  ctx->total_packets = (data.size() + ctx->packet_size - 1) / ctx->packet_size;
  ctx->current_packet = 1;
  progress_.is_ps_phase = is_ps;

  auto handle_error = [this, callback](FirmwareUpdateStatus error) {
    upgrading_ = false;
    upgrade_status_ = UpgradeStatus::IDLE;
    if (update_callback_)
      update_callback_(error);
    callback(false);
  };

  if (!ctx->is_start_frame_sent) {
    ctx->is_start_frame_sent = true;
    auto start_frame =
      ControlProtocol::BuildRequestFrame(0xA4, ctx->subCmd, 0x00, 0x00);
    UnifiedLog("TW_INFO", std::string("Sending start frame..."));
    SAFE_SPDLOG_INFO("test_logger", "{}", std::string("Sending start frame..."));

    channel_.SendAndWaitForAckAsync(
      start_frame,
      [this, ctx, callback, handle_error](bool success) {
        if (!success) {
          handle_error(FirmwareUpdateStatus::ERR_START_TRANSMISSION);
          return;
        }
        UnifiedLog("TW_INFO", std::string(
                             "Start frame ACK received, begin data transmission"));
        SAFE_SPDLOG_INFO(
          "test_logger", "{}",
          std::string("Start frame ACK received, begin data transmission"));
        SendFirstDataPacket(ctx, callback, handle_error);
      },
      "Start transmission", TW360Communicator::RETRY_INTERVAL_MS_REQUEST,
      TW360Communicator::MAX_RETRIES_REQUEST);
    return;
  }

  SendFirstDataPacket(ctx, callback, handle_error);
}

void NetworkOta::SendFirstDataPacket(
  std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
  const std::function<void(FirmwareUpdateStatus)> &handle_error) {
  if (ctx->current_packet > ctx->total_packets) {
    callback(true);
    return;
  }
  PrepareAndSendPacket(ctx, callback, handle_error);
}

void NetworkOta::PrepareAndSendPacket(
  std::shared_ptr<SendContext> ctx, std::function<void(bool)> callback,
  const std::function<void(FirmwareUpdateStatus)> &handle_error) {
  size_t offset = (ctx->current_packet - 1) * ctx->packet_size;
  size_t size = std::min(ctx->packet_size, ctx->data.size() - offset);
  auto packet_data = std::vector<uint8_t>(ctx->data.begin() + offset,
                                          ctx->data.begin() + offset + size);

  auto data_frame = ControlProtocol::BuildDataFrame(
    packet_data, ctx->subCmd, ctx->cmdParam,
    static_cast<uint32_t>(ctx->current_packet),
    static_cast<uint32_t>(ctx->total_packets),
    static_cast<uint32_t>(ctx->packet_size));

  channel_.SendAndWaitForAckAsync(
    data_frame,
    [this, ctx, callback, handle_error](bool success) {
      if (!success) {
        handle_error(FirmwareUpdateStatus::ERR_SENDING_DATA);
        return;
      }

      ctx->current_packet++;
      progress_.sent_packets++;
      const int percent =
        ctx->total_packets == 0
          ? 100
          : static_cast<int>((progress_.sent_packets * 100) / ctx->total_packets);
      const int bucket = percent / 10;
      if (bucket != ctx->last_logged_bucket ||
          progress_.sent_packets == ctx->total_packets) {
        ctx->last_logged_bucket = bucket;
        UnifiedLog("TW_INFO",
                   std::string("[OTA] ") +
                     (ctx->is_ps ? "Updating MainBoard " : "Updating DataBoard ") +
                     std::to_string(percent) + "% (" +
                     std::to_string(progress_.sent_packets) + "/" +
                     std::to_string(ctx->total_packets) + ")");
      }
      if (update_callback_) {
        update_callback_(FirmwareUpdateStatus::UPDATE_IN_PROGRESS);
      }

      if (ctx->current_packet <= ctx->total_packets) {
        PrepareAndSendPacket(ctx, callback, handle_error);
      } else {
        upgrading_ = false;
        upgrade_status_ = UpgradeStatus::COMPLETED;
        if (!ctx->is_ps)
          UnifiedLog("TW_INFO",
                     std::string("[STATUS] Update completed! Current status: ") + GetStatus());
        SAFE_SPDLOG_INFO(
          "test_logger", "{}",
          std::string("[STATUS] Update completed! Current status: ") + GetStatus());
        callback(true);
      }
    },
    "Data packet", TW360Communicator::RETRY_INTERVAL_MS_PACKAGE,
    TW360Communicator::MAX_RETRIES_PACKAGE);
}

} // namespace tanway
