#pragma once

// Shared control-plane framing: CRC, request/param/data/ACK frames, ACK codes.
// Must not include LidarDevice.h.

#include "SerialCrc16.h"

#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace tanway {
namespace ControlProtocol {

constexpr size_t kParamDataSize = 192;
constexpr size_t kDefaultPackageDataSize = 128;

enum AckStatus {
  ACK_SUCCESS = 1,
  ERROR_ACK_WRONG_LENGTH = -1,
  ERROR_ACK_WRONG_HEADRE = -2,
  ERROR_ACK_WRONG_DATATYPE = -3,
  ERROR_ACK_WRONG_MAINCMD = -4,
  ERROR_ACK_WRONG_SUBCMD = -5,
  ERROR_ACK_WRONG_STATUS = -6,

  ACK_DEVICE_BUSY = 0xB1,
  ACK_FW_VERSION_MISMATCH = 0xB2,

  ERROR_ACK_UNSUPPORTED_MODE = 0xE1,
  ERROR_ACK_WRONG_DATA_LENGTH = 0xE2,
  ERROR_ACK_WRONG_DATA = 0xE3,
  ERROR_ACK_WRONG_KEY = 0xE4,
  ERROR_ACK_DIAG_CONFIG = 0xE5,

  ERROR_ACK_UPGRADE_CHECK = 0xFA,
  ERROR_ACK_UPGRADE_WRITE = 0xFB,
  ERROR_ACK_UPGRADE_ERASE = 0xFC,
  ERROR_ACK_UPGRADE_BACKUP = 0xFD,
};

inline uint16_t Crc16(const uint8_t *data, size_t len) {
  return CalculateSerialModbusCrc16(data, len);
}

inline uint16_t Crc16(const std::vector<uint8_t> &data) {
  return Crc16(data.data(), data.size());
}

// Extract one validated frame; retain incomplete bytes for stream transports.
bool PopFrame(std::vector<uint8_t> &buffer, std::vector<uint8_t> &frame);

std::vector<uint8_t> BuildRequestFrame(uint8_t main_cmd, uint8_t sub_cmd,
                                       uint8_t cmd_param = 0x00,
                                       uint8_t cmd_content = 0x00);
std::vector<uint8_t> BuildParamFrame(const std::vector<uint8_t> &data,
                                     uint8_t main_cmd, uint8_t sub_cmd,
                                     uint8_t cmd_param = 0x00);
std::vector<uint8_t> BuildDataFrame(const std::vector<uint8_t> &payload,
                                    uint8_t sub_cmd, uint8_t cmd_param,
                                    uint32_t current_pkg, uint32_t total_pkg,
                                    uint32_t packet_size);
std::vector<uint8_t> BuildAckFrame(uint8_t sub_cmd);

int CheckAck(const std::vector<uint8_t> &request,
             const std::vector<uint8_t> &response);

// S360 ACK policy differs from the legacy TW360 ACK policy above.
bool IsOtaWriteSubCmd(uint8_t subCmd);
int CheckS360Ack(const std::vector<uint8_t> &request,
                 const std::vector<uint8_t> &response, uint8_t otaSubCmd);
const char *RingTypeStatusText(uint8_t status);
const char *OtaStatusText(uint8_t status);

std::string StatusDescription(uint8_t status);

template <typename T>
std::string FormatStatusHex(T status, const std::string &prefix = "") {
  std::ostringstream oss;
  oss << prefix << "0x" << std::uppercase << std::setw(2) << std::setfill('0')
      << std::hex << static_cast<unsigned int>(status);
  return oss.str();
}

}
} // namespace tanway::ControlProtocol
