#pragma once

#include <functional>
#include <string>

namespace tanway {

// 上位机 DlgOTAUpgrade 的无 Qt 移植：TCP :4000，SHA256 + RSA + AES-CBC。
// 不依赖 ControlProtocol / 压缩包。
struct TcpScopeOtaOptions {
  // 为 true 时不读固件偏移 5，发送帧 param_type 使用下面的值。
  bool fixed_param_type = false;
  uint8_t param_type = 0;
  // MCU：固件传输回包只有 exe_result==0x00 继续，0x37 结束本次升级。
  bool mcu_reply = false;
};

int RunTcpScopeOta(const std::string &bin_path, const std::string &lidar_ip,
                   const std::string &private_key_path,
                   const std::function<void(int percent, const std::string &stage)> &progress,
                   std::string *error, const TcpScopeOtaOptions &options = {});

}  // namespace tanway
