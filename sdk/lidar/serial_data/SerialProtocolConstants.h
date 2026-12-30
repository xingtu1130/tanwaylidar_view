#pragma once

#include <cstddef>
#include <cstdint>

namespace tanway {

// 串口协议编译期常量（SCREAMING_SNAKE_CASE，与 SerialOutputProtocol 等类型名区分）。

// A 口数据流帧头：EE DD（点云 / IMU / DIF）
constexpr uint8_t SERIAL_DATA_MAGIC_0 = 0xEE;
constexpr uint8_t SERIAL_DATA_MAGIC_1 = 0xDD;
// B 口控制流帧头：FF AA（查询 / 设置 / OTA）
constexpr uint8_t SERIAL_CONTROL_MAGIC_0 = 0xFF;
constexpr uint8_t SERIAL_CONTROL_MAGIC_1 = 0xAA;

constexpr size_t SERIAL_DATA_HEADER_SIZE = 16;      // EE DD 固定头长度（含 pkgType/echoMode）
constexpr size_t SERIAL_DATA_RX_BUFFER_SIZE = 8192; // A 口接收滑动窗口上限

// buffer[14]=pkgType, buffer[15]=echoMode（见 ResolveSerialPacketLength）
constexpr size_t SERIAL_PACKET_FRAME_OFFSET = 16;    // 帧号（2 字节 BE）
constexpr size_t SERIAL_PACKET_IN_FRAME_OFFSET = 18; // 帧内包号（2 字节 BE）
// 兼容旧名：全局排序 key 由帧号×每帧包数+帧内包号 计算，非固定偏移
constexpr size_t SERIAL_PACKET_INDEX_OFFSET = SERIAL_PACKET_IN_FRAME_OFFSET;

inline uint16_t SerialPacketReadU16BE(const uint8_t *data, size_t offset) {
  return static_cast<uint16_t>((static_cast<uint16_t>(data[offset]) << 8) | static_cast<uint16_t>(data[offset + 1]));
}

// EE DD 点云：全局包序号 = frameIndex * packetsPerFrame + inFrameIndex
inline uint32_t ResolveSerialPointCloudGlobalIndex(const uint8_t *data,
                                                   size_t len,
                                                   uint32_t packets_per_frame) {
  if (!data || len < SERIAL_PACKET_IN_FRAME_OFFSET + 2) {
    return 0;
  }
  const uint32_t frame =
    SerialPacketReadU16BE(data, SERIAL_PACKET_FRAME_OFFSET);
  const uint32_t in_frame =
    SerialPacketReadU16BE(data, SERIAL_PACKET_IN_FRAME_OFFSET);
  if (packets_per_frame == 0) {
    return in_frame;
  }
  return frame * packets_per_frame + in_frame;
}
constexpr uint8_t SERIAL_PACKET_TYPE_POINT_CLOUD = 0x01;
constexpr uint8_t SERIAL_PACKET_TYPE_IMU = 0x02;
constexpr uint8_t SERIAL_PACKET_TYPE_DIF = 0x03;
constexpr size_t SERIAL_DIF_FRAME_SIZE = 106;
constexpr size_t S24_ETH_DIF_FRAME_SIZE = 1024;
// IMU/DIF 串口包固定尾同步字（临时校验，待协议稳定后可移除）
constexpr uint8_t SERIAL_DATA_TAIL_0 = 0xCC;
constexpr uint8_t SERIAL_DATA_TAIL_1 = 0xCC;

inline bool VerifySerialImuDifTail(const uint8_t *data, size_t len) {
  return len >= 2 && data[len - 2] == SERIAL_DATA_TAIL_0 && data[len - 1] == SERIAL_DATA_TAIL_1;
}

// 常见波特率参考值（拓扑由 SetSerialDualPortFlag 显式声明，不再用波特率推断）
constexpr int CONTROL_PORT_BAUD_PLATFORM = 4000000;   // 单路控制口常见值
constexpr int CONTROL_PORT_BAUD_S_CUSTOMER = 3000000; // 双路控制口常见值
constexpr int DATA_PORT_BAUD_S_CUSTOMER = 3000000;    // 双路数据口常见值

} // namespace tanway
