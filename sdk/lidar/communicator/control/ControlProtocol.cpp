#include "ControlProtocol.h"
#include <algorithm>

#include "spdlogger_init.h"
#include "utils.h"

#include <sstream>

namespace tanway {
namespace ControlProtocol {
namespace {

void AppendCrcAndTail(std::vector<uint8_t> &frame) {
  const uint16_t crc =
    Crc16(std::vector<uint8_t>(frame.begin() + 2, frame.end()));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.insert(frame.end(), {0xEE, 0xEE});
}

} // namespace

const char *RingTypeStatusText(uint8_t status) {
  switch (status) {
  case 0x00:
    return "Set ring type success";
  case 0xB1:
    return "Device busy";
  case 0xF2:
    return "Set ring type failed";
  case 0xC2:
    return "Invalid command parameter";
  case 0xE1:
    return "Command parameter does not match lidar beam type";
  default:
    return "Unknown ring type switch error";
  }
}

const char *OtaStatusText(uint8_t status) {
  switch (status) {
  case 0xB1:
    return "Device busy";
  case 0xB2:
    return "Firmware version mismatch";
  case 0xE1:
    return "Current mode does not support this protocol";
  case 0xE2:
    return "Data length error";
  case 0xE3:
    return "Data content error";
  case 0xE4:
    return "Key error";
  case 0xE5:
    return "Diagnostic configuration error";
  case 0xEC:
    return "Work mode not in OTA";
  case 0xE7:
    return "Packet header error";
  case 0xEB:
    return "MB time out";
  case 0xFA:
    return "Upgrade verification error";
  case 0xFB:
    return "Upgrade write data error";
  case 0xFC:
    return "Upgrade erase error";
  case 0xFD:
    return "Upgrade backup error";
  default:
    return "Unknown OTA error";
  }
}

bool IsOtaWriteSubCmd(uint8_t sub_cmd) {
  switch (sub_cmd) {
  case 0xD3:
  case 0xD5:
  case 0xD6:
  case 0xD7:
  case 0xD8:
    return true;
  default:
    return false;
  }
}

int CheckS360Ack(const std::vector<uint8_t> &request_frame,
                                    const std::vector<uint8_t> &response,
                                    uint8_t ota_sub_cmd) {
  if (request_frame.size() < 36 || response.size() < 36) {
    return -1;
  }
  if (response[0] != 0xFF || response[1] != 0xAA || response[13] != 0x02) {
    return -2;
  }
  const uint8_t req_main = request_frame[24];
  const uint8_t req_sub = request_frame[25];
  const uint8_t ack_main = response[24];
  const uint8_t ack_sub = response[25];
  const uint8_t status = response[28];

  const bool is_write_flow = (req_sub & 0xF0) == 0xD0;
  if (is_write_flow) {
    if ((ack_sub & 0xF0) != 0xD0) {
      return -3;
    }
    if (!(ack_main == 0xA4 || ack_main == 0xA5)) {
      return -3;
    }
    if (!IsOtaWriteSubCmd(ota_sub_cmd)) {
      return status == 0x00 ? 1 : status;
    }
    if (status == 0x00) {
      return 1;
    }
    // 0xEB：与超时相同，走普通超时重发
    if (status == 0xEB) {
      return 3;
    }
    if (status == 0xE3 || status == 0xE7 || status == 0xB1) {
      return 2;
    }
    return -4;
  }

  if (ack_main != req_main || ack_sub != req_sub) {
    return -3;
  }
  if (req_main == 0xA0 && req_sub == 0x51 && status == 0xB1) {
    return 1;
  }
  return status == 0x00 ? 1 : status;
}

bool PopFrame(std::vector<uint8_t> &rx_buffer,
                       std::vector<uint8_t> &frame) {
  static const uint8_t kHead[2] = {0xFF, 0xAA};
  static constexpr size_t kMinContentLen = 32;
  static constexpr size_t kMaxContentLen = 8192;
  while (true) {
    auto head = std::search(rx_buffer.begin(), rx_buffer.end(), std::begin(kHead),
                            std::end(kHead));
    if (head == rx_buffer.end()) {
      if (rx_buffer.size() > 2048) {
        const uint8_t last = rx_buffer.back();
        rx_buffer.clear();
        if (last == 0xFF) {
          rx_buffer.push_back(0xFF);
        }
      }
      return false;
    }
    if (head != rx_buffer.begin()) {
      rx_buffer.erase(rx_buffer.begin(), head);
    }

    if (rx_buffer.size() < 4) {
      return false;
    }

    const size_t content_len =
      (static_cast<size_t>(rx_buffer[2]) << 8) | rx_buffer[3];
    if (content_len < kMinContentLen || content_len > kMaxContentLen) {
      rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + 2);
      continue;
    }

    const size_t total_len = content_len + 4;
    if (rx_buffer.size() < total_len) {
      return false;
    }

    if (rx_buffer[total_len - 2] != 0xEE || rx_buffer[total_len - 1] != 0xEE) {
      rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + 2);
      continue;
    }

    const uint16_t calc =
      CalculateSerialModbusCrc16(rx_buffer.data() + 2, content_len - 2);
    const uint16_t stored =
      (static_cast<uint16_t>(rx_buffer[content_len]) << 8) | static_cast<uint16_t>(rx_buffer[content_len + 1]);
    if (calc != stored) {
      rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + 2);
      continue;
    }

    frame.assign(rx_buffer.begin(),
                 rx_buffer.begin() + static_cast<long>(total_len));
    rx_buffer.erase(rx_buffer.begin(),
                    rx_buffer.begin() + static_cast<long>(total_len));
    return true;
  }
}

std::vector<uint8_t> BuildRequestFrame(uint8_t main_cmd, uint8_t sub_cmd,
                                       uint8_t cmd_param, uint8_t cmd_content) {
  std::vector<uint8_t> request;
  request.insert(request.end(), {0xFF, 0xAA, 0x00, 0x20});
  request.insert(request.end(), 8, 0x00);
  request.push_back(0x03);
  request.push_back(0x01);
  request.push_back(0x00);
  request.insert(request.end(), 9, 0x00);
  request.push_back(main_cmd);
  request.push_back(sub_cmd);
  request.push_back(0x00);
  request.push_back(cmd_param);
  if (cmd_param == 0x04 || cmd_param == 0x05) {
    request.push_back(cmd_content);
  } else {
    request.push_back(0x00);
  }
  request.insert(request.end(), 3, 0x00);
  AppendCrcAndTail(request);
  return request;
}

std::vector<uint8_t> BuildParamFrame(const std::vector<uint8_t> &data,
                                     uint8_t main_cmd, uint8_t sub_cmd,
                                     uint8_t cmd_param) {
  std::vector<uint8_t> frame;
  frame.insert(frame.end(), {0xFF, 0xAA, 0x00, 0xFC});
  frame.insert(frame.end(), 8, 0x00);
  frame.push_back(0x03);
  frame.push_back(0x01);
  frame.insert(frame.end(), 10, 0x00);
  frame.push_back(main_cmd);
  frame.push_back(sub_cmd);
  frame.insert(frame.end(), {0x00, cmd_param});
  frame.insert(frame.end(), data.begin(), data.end());
  if (data.size() < kParamDataSize) {
    frame.insert(frame.end(), kParamDataSize - data.size(), 0x00);
  }
  frame.insert(frame.end(), 32, 0x00);
  AppendCrcAndTail(frame);
  return frame;
}

std::vector<uint8_t> BuildDataFrame(const std::vector<uint8_t> &payload,
                                    uint8_t sub_cmd, uint8_t cmd_param,
                                    uint32_t current_pkg, uint32_t total_pkg,
                                    uint32_t packet_size) {
  std::vector<uint8_t> frame;
  const uint16_t frame_len = static_cast<uint16_t>(32 + packet_size);
  frame.insert(frame.end(), {0xFF, 0xAA});
  frame.push_back(static_cast<uint8_t>((frame_len >> 8) & 0xFF));
  frame.push_back(static_cast<uint8_t>(frame_len & 0xFF));
  frame.insert(frame.end(), 8, 0x00);
  frame.push_back(0x03);
  frame.push_back(0x01);
  frame.insert(frame.end(), 10, 0x00);
  frame.push_back(0xA5);
  frame.push_back(sub_cmd);
  frame.push_back(0x00);
  frame.push_back(cmd_param);
  frame.push_back(static_cast<uint8_t>((total_pkg >> 8) & 0xFF));
  frame.push_back(static_cast<uint8_t>(total_pkg & 0xFF));
  frame.push_back(static_cast<uint8_t>((current_pkg >> 8) & 0xFF));
  frame.push_back(static_cast<uint8_t>(current_pkg & 0xFF));
  frame.insert(frame.end(), payload.begin(), payload.end());
  if (payload.size() < packet_size) {
    frame.insert(frame.end(), packet_size - payload.size(), 0x00);
  }
  AppendCrcAndTail(frame);
  return frame;
}

std::vector<uint8_t> BuildAckFrame(uint8_t sub_cmd) {
  std::vector<uint8_t> ack;
  ack.insert(ack.end(), {0xFF, 0xAA, 0x00, 0x20});
  ack.insert(ack.end(), 8, 0x00);
  ack.push_back(0x03);
  ack.push_back(0x02);
  ack.push_back(0x00);
  ack.insert(ack.end(), 9, 0x00);
  ack.push_back(0xA5);
  ack.push_back(sub_cmd);
  ack.insert(ack.end(), 6, 0x00);
  AppendCrcAndTail(ack);
  return ack;
}

std::string StatusDescription(uint8_t status) {
  switch (status) {
  case ACK_DEVICE_BUSY:
    return "Device busy";
  case ACK_FW_VERSION_MISMATCH:
    return "Firmware version mismatch";
  case ERROR_ACK_UNSUPPORTED_MODE:
    return "Unsupported mode";
  case ERROR_ACK_WRONG_DATA_LENGTH:
    return "Data length error";
  case ERROR_ACK_WRONG_DATA:
    return "Data content error";
  case ERROR_ACK_WRONG_KEY:
    return "Key error";
  case ERROR_ACK_DIAG_CONFIG:
    return "Diagnostic config error";
  case ERROR_ACK_UPGRADE_CHECK:
    return "Upgrade verification failed";
  case ERROR_ACK_UPGRADE_WRITE:
    return "Upgrade write failed";
  case ERROR_ACK_UPGRADE_ERASE:
    return "Upgrade erase failed";
  case ERROR_ACK_UPGRADE_BACKUP:
    return "Upgrade backup failed";
  default:
    return "Unknown status";
  }
}

int CheckAck(const std::vector<uint8_t> &request,
             const std::vector<uint8_t> &response) {
  if (response.size() < 36) {
    UnifiedLog("TW_ERR", std::string("Invalid ACK response length: ") + std::to_string(response.size()));
    return ERROR_ACK_WRONG_LENGTH;
  }

  if (response[0] != 0xFF || response[1] != 0xAA) {
    std::ostringstream oss;
    oss << "Error: Invalid packet header (expected FF AA), received: "
        << std::hex << static_cast<unsigned int>(response[0]) << " "
        << static_cast<unsigned int>(response[1]);
    UnifiedLog("TW_ERR", oss.str());
    return ERROR_ACK_WRONG_HEADRE;
  }

  if (response[13] != 0x02) {
    std::ostringstream oss;
    oss << "Error: Invalid ACK response, expected 0x02, received: " << std::hex
        << static_cast<unsigned int>(response[13]);
    UnifiedLog("TW_ERR", oss.str());
    return ERROR_ACK_WRONG_DATATYPE;
  }

  const uint8_t main_cmd = request.size() > 24 ? request[24] : 0;
  const uint8_t sub_cmd = request.size() > 25 ? request[25] : 0;
  const uint8_t ack_main = response[24];
  const uint8_t ack_sub = response[25];
  if (main_cmd != ack_main) {
    std::ostringstream oss;
    oss << "Error: ACK response main command mismatch, expected: " << std::hex
        << static_cast<unsigned int>(main_cmd)
        << ", received: " << static_cast<unsigned int>(ack_main);
    UnifiedLog("TW_ERR", oss.str());
    return ERROR_ACK_WRONG_MAINCMD;
  }
  if (sub_cmd != ack_sub) {
    std::ostringstream oss;
    oss << "Error: ACK response sub command mismatch, expected: " << std::hex
        << static_cast<unsigned int>(sub_cmd)
        << ", received: " << static_cast<unsigned int>(ack_sub);
    UnifiedLog("TW_ERR", oss.str());
    return ERROR_ACK_WRONG_SUBCMD;
  }

  const uint8_t status = response[28];
  if (status != 0x00) {
    std::ostringstream oss;
    oss << "ACK response status error: " << FormatStatusHex(status) << " ("
        << StatusDescription(status) << ")";
    UnifiedLog("TW_ERR", oss.str());
    return status;
  }
  return ACK_SUCCESS;
}

}
} // namespace tanway::ControlProtocol
