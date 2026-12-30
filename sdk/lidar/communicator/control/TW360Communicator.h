#pragma once

#include "ControlProtocol.h"
#include "common.h"
#include "spdlogger_init.h"
#include "utils.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace tanway {
class NetworkOta;

class TW360Communicator : public std::enable_shared_from_this<TW360Communicator> {
public:
  static const size_t PACKAGE_DATA_SIZE = 128;
  static const size_t PARAM_DATA_SIZE = 192;
  static const size_t TOTAL_PACKAGES = 6;               // 组合帧总包数
  static const size_t DATA_OFFSET = 32;                 // 组合帧数据偏移量
  static const size_t DATA_LENGTH = 160;                // 组合帧数据长度
  static const size_t MAX_RETRIES_PACKAGE = 10;         // 数据包的最大重试次数
  static const size_t MAX_RETRIES_REQUEST = 20;         // 请求帧的最大重试次数
  static const size_t RETRY_INTERVAL_MS_PACKAGE = 1000; // 数据包的超时时间，默认1s
  static const size_t RETRY_INTERVAL_MS_REQUEST = 5000; // 请求帧的超时时间，默认5s

  // 固件升级状态码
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
  using ACKStatus = ControlProtocol::AckStatus;

  enum class AckMode {
    NORMAL,     // 只需要等待ACK确认
    DATA_STREAM // 需要等待ACK确认后继续接收数据
  };

public:
  static std::shared_ptr<TW360Communicator>
  Create(const std::string &local_ip, int local_send_port,
         int local_receive_port, const std::string &lidar_ip,
         int max_retries = 5, int retry_interval_ms = 2000);

  void SetLidarMode(LidarMode mode, std::function<void(bool)> callback);
  template <typename T>
  void SetLidarParam(const T &config,
                     std::function<std::vector<uint8_t>(const T &)> processFunc,
                     std::function<void(bool)> callback,
                     const std::string &description = "SetLidarParam") {
    auto ctx = std::make_shared<RequestContext>();
    (void)ctx;
    (void)description;

    std::lock_guard<std::mutex> lock(mutex_);

    uint8_t mainCmd = 0xA1;
    uint8_t subCmd = 0x22; // 表示参数配置帧
    uint8_t cmdParam = 0x00;

    std::vector<uint8_t> paramFrame = processFunc(config);
    std::vector<uint8_t> requestFrame =
      ControlProtocol::BuildParamFrame(paramFrame, mainCmd, subCmd, cmdParam);

    SendAndWaitForAckAsync(requestFrame, callback, "description", 2000);
  }

  void SetLidarExtrinsic(ExtrinsicParams params,
                         std::function<void(bool)> callback);

  void QueryLidarExtrinsic(
    std::function<void(bool, ExtrinsicParams)> callback);

  void SetLidarNetworkConfig(NetworkConfig params,
                             std::function<void(bool)> callback);

  void SetLidarRegister(RegisterParam params,
                        std::function<void(bool)> callback);

  int StartUpdateLidar(const std::string &path, uint32_t ps_hardware_version = 0x00,
                       uint32_t pl_hardware_version = 0x00);
  // ScopeX2：沿用本通道，只发数据板。不影响 StartUpdateLidar。
  int StartUpdateDataBoard(const std::string &path,
                           uint32_t pl_hardware_version = 0x00);

  int GetUpdateProgress() const;

  std::string GetUpdateStatus() const;

  void SetUpdateCallback(std::function<void(FirmwareUpdateStatus)> callback);

  void QueryLidarInfo(
    std::function<void(bool, const std::vector<uint8_t> &)> callback);

  ~TW360Communicator();

private:
  TW360Communicator();
  static FirmwareUpdateStatus
  MapNetworkFirmwareStatus(int status);

  std::function<void(FirmwareUpdateStatus)> update_callback_;
  friend class NetworkOta;
  struct Worker;
  std::shared_ptr<Worker> worker_;
  std::unique_ptr<NetworkOta> network_ota_;
  std::mutex mutex_;
  struct RequestContext {};

  void SendAndWaitForAckAsync(const std::vector<uint8_t> &frame,
                              std::function<void(bool)> callback,
                              const std::string &description = "Request",
                              int timeout_ms = RETRY_INTERVAL_MS_PACKAGE,
                              int max_retries = MAX_RETRIES_PACKAGE);

  void SendAndWaitForAckAsync(
    const std::vector<uint8_t> &frame,
    std::function<void(bool, const std::vector<uint8_t> &)> callback,
    const std::string &description = "Request", int timeout_ms = 1000,
    AckMode mode = AckMode::NORMAL);

  // 将一个字节数组按规则写入结果 vector<uint8_t>
  void WriteBytesToResult(const uint8_t *data, size_t length, uint16_t &address,
                          std::vector<uint8_t> &output) {
    for (size_t i = 0; i < length; ++i) {
      uint8_t addrHigh = static_cast<uint8_t>((address >> 8) & 0xFF);
      uint8_t addrLow = static_cast<uint8_t>(address & 0xFF);

      output.push_back(addrHigh);
      output.push_back(addrLow);
      output.push_back(0x00);    // 固定为 0x00
      output.push_back(data[i]); // 数据字节

      ++address;
    }
  }
  std::vector<uint8_t> ProcessExtrinsicParams(const ExtrinsicParams &params) {
    std::vector<uint8_t> byteResults;
    // 计算初始地址（158 = 0x9E）
    uint16_t address = 158;
    int16_t x_int = static_cast<int16_t>(params.x * 100);
    int16_t y_int = static_cast<int16_t>(params.y * 100);
    int16_t z_int = static_cast<int16_t>(params.z * 100);
    int16_t roll_int = static_cast<int16_t>(NormalizeAngle(params.roll) * 10);
    int16_t pitch_int = static_cast<int16_t>(NormalizeAngle(params.pitch) * 10);
    int16_t yaw_int = static_cast<int16_t>(NormalizeAngle(params.yaw) * 10);

    auto writeParams = [&](int16_t param) {
      uint8_t dataBytes[2]; // 参数
      Int16ToBytes(param, dataBytes);
      WriteBytesToResult(dataBytes, 2, address, byteResults);
    };
    writeParams(x_int);     // x
    writeParams(y_int);     // y
    writeParams(z_int);     // z
    writeParams(roll_int);  // roll
    writeParams(pitch_int); // pitch
    writeParams(yaw_int);   // yaw

    return byteResults;
  }
  std::vector<uint8_t> ProcessNetworkConfig(const NetworkConfig &params) {
    std::vector<uint8_t> byteResults;
    // 计算初始地址（196 = 0xC4）
    uint16_t address = 196;
    // 写入IP地址
    auto local_ip_bytes = ParseIpToBytes(params.local_ip);
    auto gateway_bytes = ParseIpToBytes(params.gateway);
    auto subnet_bytes = ParseIpToBytes(params.subnet_mask);
    auto send_ip_bytes = ParseIpToBytes(params.send_ip);

    WriteBytesToResult(send_ip_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(gateway_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(subnet_bytes.data(), 4, address, byteResults);
    WriteBytesToResult(local_ip_bytes.data(), 4, address, byteResults);

    // 写入端口
    auto writePort = [&](uint16_t port) {
      uint8_t bytes[2]; // 参数
      Int16ToBytes(port, bytes);
      WriteBytesToResult(bytes, 2, address, byteResults);
    };

    writePort(params.pcf_port);
    writePort(params.dif_port);
    writePort(params.imu_port);

    // 写入协议类型（uint8_t）
    WriteBytesToResult(&params.protocol_type, 1, address, byteResults);

    return byteResults;
  }
  std::vector<uint8_t> ProcessRegisterParam(const RegisterParam &params) {
    std::vector<uint8_t> byteResults;
    uint16_t address = params.address;
    // 根据value_size转换字节序
    switch (params.value_size) {
    case 1: {
      uint8_t byte = static_cast<uint8_t>(params.value);
      WriteBytesToResult(&byte, 1, address, byteResults);
      break;
    }
    case 2: {
      uint8_t bytes[2];
      Int16ToBytes(static_cast<uint16_t>(params.value), bytes);
      WriteBytesToResult(bytes, 2, address, byteResults);
      break;
    }
    case 4: {
      uint8_t bytes[4];
      Int32ToBytes(params.value, bytes);
      WriteBytesToResult(bytes, 4, address, byteResults);
      break;
    }
    default:
      throw std::invalid_argument("Invalid value size");
    }

    return byteResults;
  }
  double NormalizeAngle(double angle_deg) {
    double result = std::fmod(angle_deg, 360.0);
    if (result < 0.0) {
      result += 360.0;
    }
    return result;
  }
};

} // namespace tanway
