#include "S360Communicator.h"

#include "ControlProtocol.h"
#include "spdlogger_init.h"

#include <sstream>

namespace tanway {

S360Communicator::S360Communicator(std::unique_ptr<IControlTransport> transport)
    : session_(std::move(transport)), ota_(new S360Ota(session_)) {}

std::shared_ptr<S360Communicator> S360Communicator::Create(std::unique_ptr<IControlTransport> transport) {
  return std::shared_ptr<S360Communicator>(new S360Communicator(std::move(transport)));
}

S360Communicator::~S360Communicator() {
  Close();
}

bool S360Communicator::Open() { return session_.Open(); }
bool S360Communicator::Reopen() { return session_.Open(); }

void S360Communicator::Close() {
  session_.Close();
}

bool S360Communicator::IsOpen() const {
  return session_.IsOpen();
}

int S360Communicator::StartUpdateLidar(const std::string &path,
                                             const UpgradeOptions &options) {
  auto transaction = session_.BeginTransaction();
  return ota_->Start(path, options);
}

int S360Communicator::StartUpdateLidar(const std::string &path) {
  UpgradeOptions options;
  return StartUpdateLidar(path, options);
}

int S360Communicator::GetUpdateProgress() const {
  return ota_ ? ota_->GetProgress() : 0;
}

std::string S360Communicator::GetUpdateStatus() const {
  return ota_ ? ota_->GetStatus() : "";
}

void S360Communicator::SetUpdateCallback(
  std::function<void(FirmwareUpdateStatus)> callback) {
  if (ota_) {
    ota_->SetCallback(std::move(callback));
  }
}

bool S360Communicator::SetLidarRingType(uint8_t ringType,
                                               int ack_timeout_ms,
                                               int max_retries) {
  auto transaction = session_.BeginTransaction();
  if (!IsOpen()) {
    UnifiedLog("TW_ERR", "SetLidarRingType: control transport is not open");
    return false;
  }
  if (!IsKnownSerialWorkParamsRingType(ringType)) {
    UnifiedLog("TW_ERR", "SetLidarRingType: invalid ringType=" + std::to_string(ringType));
    return false;
  }

  const auto frame =
    ControlProtocol::BuildRequestFrame(0xA0, 0x51, 0x05, ringType);
  if (!session_.SendAndWaitForAck(frame, ack_timeout_ms, max_retries)) {
    UnifiedLog("TW_ERR", "SetLidarRingType: ACK failed, ringType=" + std::to_string(ringType));
    return false;
  }
  UnifiedLog("TW_INFO", "SetLidarRingType: success, ringType=" + std::to_string(ringType));
  return true;
}

bool S360Communicator::SetLidarExtrinsic(const ExtrinsicParams &params,
                                               int ack_timeout_ms,
                                               int max_retries) {
  auto transaction = session_.BeginTransaction();
  if (!IsOpen()) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: control transport is not open");
    return false;
  }
  if (ota_ && ota_->Upgrading()) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: upgrade in progress");
    return false;
  }
  if (params.x > 327.67 || params.x < -327.68) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param x=" + std::to_string(params.x));
    return false;
  }
  if (params.y > 327.67 || params.y < -327.68) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param y=" + std::to_string(params.y));
    return false;
  }
  if (params.z > 327.67 || params.z < -327.68) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param z=" + std::to_string(params.x));
    return false;
  }
  if (params.roll >= 360 || params.roll < 0) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param roll=" + std::to_string(params.roll));
    return false;
  }
  if (params.pitch >= 360 || params.pitch < 0) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param pitch=" + std::to_string(params.pitch));
    return false;
  }
  if (params.yaw >= 360 || params.yaw < 0) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: invalid param yaw=" + std::to_string(params.yaw));
    return false;
  }

  session_.FlushRxBuffer();
  const auto payload = BuildExtrinsicWorkParamWritePayload(params);
  const auto frame =
    ControlProtocol::BuildParamFrame(payload, 0xA1, 0x22, 0x00);
  if (!session_.SendAndWaitForAck(frame, ack_timeout_ms, max_retries)) {
    UnifiedLog("TW_ERR", "SetLidarExtrinsic: ACK failed");
    return false;
  }
  return true;
}

bool S360Communicator::SetLidarMode(LidarMode mode, int ack_timeout_ms,
                                          int max_retries) {
  auto transaction = session_.BeginTransaction();
  if (!IsOpen()) {
    UnifiedLog("TW_ERR", "SetLidarMode: control transport is not open");
    return false;
  }

  uint8_t main_cmd = 0xA0;
  uint8_t sub_cmd = 0x51;
  uint8_t cmd_param = 0x04;
  uint8_t cmd_content = 0x00;
  switch (mode) {
  case LidarMode::WORK_MODE:
    cmd_content = 0x00;
    break;
  case LidarMode::LOWENERGY_MODE:
    cmd_content = 0x03;
    break;
  case LidarMode::STANDBY_MODE:
    cmd_content = 0x04;
    break;
  case LidarMode::OTA_MODE:
    cmd_content = 0x05;
    break;
  case LidarMode::RESET:
    cmd_param = 0x01;
    break;
  default:
    cmd_content = 0x00;
    break;
  }

  auto mode_frame =
    ControlProtocol::BuildRequestFrame(main_cmd, sub_cmd, cmd_param,
                                       cmd_content);
  std::ostringstream oss;
  oss << "Attempting to set LiDAR mode to: " << mode;
  UnifiedLog("TW_INFO", oss.str());
  return session_.SendAndWaitForAck(mode_frame, ack_timeout_ms, max_retries);
}

bool S360Communicator::QueryLidarInfo(std::vector<uint8_t> &out_data,
                                            int timeout_ms, int max_retries) {
  auto transaction = session_.BeginTransaction();
  if (!IsOpen()) {
    UnifiedLog("TW_ERR", "QueryLidarInfo: control transport is not open");
    return false;
  }
  if (ota_ && ota_->Upgrading()) {
    UnifiedLog("TW_ERR", "QueryLidarInfo: upgrade in progress");
    return false;
  }

  const auto request_frame =
    ControlProtocol::BuildRequestFrame(0xA4, 0x02, 0x00, 0x00);
  return session_.ReadParameterTable(request_frame, out_data, timeout_ms, max_retries);
}

bool S360Communicator::ReadDbHardwareVersionExtern(
    uint32_t &db_hardware_version, int timeout_ms) {
  db_hardware_version = 0;
  std::vector<uint8_t> work_params;
  // 单次 timeout_ms（默认 5s），max_retries=2 → 共尝试 3 次，避免默认 20 次重试放大阻塞。
  if (!QueryLidarInfo(work_params, timeout_ms, 2)) {
    return false;
  }
  if (work_params.size() <
      kDbHardwareVersionCodeExternOffset + kDbHardwareVersionCodeExternLen) {
    UnifiedLog("TW_ERR", "Work params too short for DB hardware version");
    return false;
  }
  db_hardware_version = ParseDbHardwareVersionFromWorkParams(work_params);
  if (db_hardware_version == kDbHardwareVersionUnread) {
    UnifiedLog("TW_ERR", "Invalid DB hardware version BCD in work params");
    return false;
  }
  return true;
}

} // namespace tanway
