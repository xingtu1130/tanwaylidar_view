#include "SerialDataPacketAssembler.h"

#include "Exception.h"

#include <algorithm>
#include <cstring>
#include <iostream>

namespace tanway {

SerialDataPacketAssembler::SerialDataPacketAssembler() :
  buffer_(SERIAL_DATA_RX_BUFFER_SIZE) {
}

void SerialDataPacketAssembler::SetResolvePacketLengthHandler(
  ResolvePacketLengthFn fn) {
  resolve_length_ = std::move(fn);
}

void SerialDataPacketAssembler::SetVerifyPointCloudCrcHandler(
  VerifyPointCloudCrcFn fn) {
  verify_crc_ = std::move(fn);
}

void SerialDataPacketAssembler::SetCompletePacketHandler(CompletePacketFn fn) {
  on_complete_ = std::move(fn);
}

void SerialDataPacketAssembler::SetReportExceptionHandler(
  ReportExceptionFn fn) {
  report_exception_ = std::move(fn);
}

void SerialDataPacketAssembler::Reset() {
  pos_ = 0;
}

size_t SerialDataPacketAssembler::FindNextMagic(const uint8_t *data, size_t pos,
                                                size_t start) {
  for (size_t i = start; i + 1 < pos; ++i) {
    if (data[i] == SERIAL_DATA_MAGIC_0 && data[i + 1] == SERIAL_DATA_MAGIC_1) {
      return i;
    }
  }
  return pos;
}

void SerialDataPacketAssembler::DiscardPrefix(size_t discard_end) {
  if (discard_end >= pos_) {
    // 丢弃后若最后一个字节是 0xEE，可能是被拆开的帧头，留到下次拼 DD
    if (pos_ > 0 && buffer_[pos_ - 1] == SERIAL_DATA_MAGIC_0) {
      buffer_[0] = SERIAL_DATA_MAGIC_0;
      pos_ = 1;
    } else {
      pos_ = 0;
    }
    return;
  }
  memmove(buffer_.data(), buffer_.data() + discard_end, pos_ - discard_end);
  pos_ -= discard_end;
}

bool SerialDataPacketAssembler::ProcessBufferedPackets() {
  while (pos_ >= 2) {
    if (buffer_[0] != SERIAL_DATA_MAGIC_0 || buffer_[1] != SERIAL_DATA_MAGIC_1) {
      const size_t next = FindNextMagic(buffer_.data(), pos_, 1);
      if (next < pos_) {
        DiscardPrefix(next);
      } else {
        DiscardPrefix(pos_);
      }
      if (report_exception_) {
        // report_exception_(TIPS_SERIAL_SYNC_LOSS,
        //                   "serial rx invalid header, resync");
      }
      continue;
    }

    if (pos_ < SERIAL_DATA_HEADER_SIZE) {
      break; // 头未收齐，等待更多字节
    }

    // EE DD 帧格式：类型与回波模式在固定偏移，包长由雷达型号决定
    const uint8_t pkg_type = buffer_[14];
    const uint8_t echo_mode = buffer_[15];
    const size_t packet_len =
      resolve_length_ ? resolve_length_(pkg_type, echo_mode) : 0;

    if (packet_len == 0) {
      const size_t next = FindNextMagic(buffer_.data(), pos_, 1);
      if (next > 1 && next < pos_) {
        DiscardPrefix(next);
      } else if (pos_ >= 1) {
        DiscardPrefix(1);
      } else {
        pos_ = 0;
      }
      if (report_exception_) {
        // report_exception_(TIPS_SERIAL_SYNC_LOSS,
        //                   "serial rx invalid packet type or echo mode");
      }
      continue;
    }

    if (pos_ < packet_len) {
      break; // 整包未收齐
    }

    // 点云包 CRC 校验
    if (pkg_type == SERIAL_PACKET_TYPE_POINT_CLOUD && verify_crc_ &&
        !verify_crc_(buffer_.data(), packet_len)) {
      if (report_exception_) {
        // report_exception_(TIPS_SERIAL_CRC_FAIL,
        //                   "serial point cloud CRC verify failed");
      }
      // 校验失败后从第3个字节开始找下一对EE DD
      const size_t next = FindNextMagic(buffer_.data(), pos_, 2);
      
      if (next < pos_) { // 找到了，将当前下标之前的数据丢弃，下一轮循环从新的EE DD头开始
        DiscardPrefix(next);
      } else { // 没找到，丢弃全部内容，如果最后一个字节是 EE 会保留在窗口中
        DiscardPrefix(pos_);
      }
      continue;
    }

    // DIF、IMU：包尾校验失败且 CRC 失败后，从第 3 个字节起找下一对 EE DD
    if ((pkg_type == SERIAL_PACKET_TYPE_IMU || pkg_type == SERIAL_PACKET_TYPE_DIF) && !VerifySerialImuDifTail(buffer_.data(), packet_len) && !verify_crc_(buffer_.data(), packet_len)) {
      const size_t next = FindNextMagic(buffer_.data(), pos_, 2);
      if (next < pos_) {
        DiscardPrefix(next);
      } else {
        DiscardPrefix(pos_);
      }
      continue;
    }

    if (!on_complete_ || !on_complete_(buffer_.data(), packet_len, pkg_type)) {
      return false; // 池满：不 memmove，下次 Feed 重试同一包
    }

    memmove(buffer_.data(), buffer_.data() + packet_len, pos_ - packet_len);
    pos_ -= packet_len;
  }
  return true;
}

bool SerialDataPacketAssembler::Feed(const uint8_t *data, size_t len) {
  if (len == 0) {
    // 无新数据时仍尝试处理 buffer（例如池满恢复后重试 dispatch）
    return ProcessBufferedPackets();
  }

  size_t offset = 0;
  while (offset < len) {
    if (pos_ >= SERIAL_DATA_RX_BUFFER_SIZE) {
      const size_t next = FindNextMagic(buffer_.data(), pos_, 0);
      DiscardPrefix(next);
      if (report_exception_) {
        // report_exception_(TIPS_SERIAL_BUFFER_OVERFLOW,
        //                   "serial rx buffer full, forced resync");
      }
    }

    const size_t space = SERIAL_DATA_RX_BUFFER_SIZE - pos_;
    const size_t copy_len = std::min(len - offset, space);
    if (copy_len == 0) {
      break;
    }
    memcpy(buffer_.data() + pos_, data + offset, copy_len);
    pos_ += copy_len;
    offset += copy_len;

    if (!ProcessBufferedPackets()) {
      return false;
    }
  }
  return true;
}

} // namespace tanway
