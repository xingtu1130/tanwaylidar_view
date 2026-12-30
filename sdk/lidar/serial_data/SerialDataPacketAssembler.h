#pragma once

#include "Exception.h"
#include "SerialProtocolConstants.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace tanway {

// EE DD 点云/IMU/DIF 串口数据流组包器（一期 Platform A 口）。
// 通过 SetXxxHandler 注入依赖，自身不持有 LidarDevice，便于单测与二期复用。
class SerialDataPacketAssembler {
public:
  // 回调类型：std::function 可绑定 lambda/成员函数，比函数指针更灵活。
  // 根据 pkgType(14) + echoMode(15) 计算整包字节数；0 表示非法组合，触发 resync。
  using ResolvePacketLengthFn =
    std::function<size_t(uint8_t pkgType, uint8_t echoMode)>;
  // 仅点云包(0x01)需要 CRC 校验。
  using VerifyPointCloudCrcFn =
    std::function<bool(const uint8_t *data, size_t len)>;
  // 组包完成：拷贝 payload 并送入 _packageList；返回 false = 池满，暂停读串口。
  using CompletePacketFn =
    std::function<bool(const uint8_t *data, size_t len, uint8_t pkgType)>;
  using ReportExceptionFn =
    std::function<void(TipsCode tipsCode, const char *message)>;

  SerialDataPacketAssembler();

  void SetResolvePacketLengthHandler(ResolvePacketLengthFn fn);
  void SetVerifyPointCloudCrcHandler(VerifyPointCloudCrcFn fn);
  void SetCompletePacketHandler(CompletePacketFn fn);
  void SetReportExceptionHandler(ReportExceptionFn fn);

  void Reset();
  // 追加串口读到的字节；len=0 时仅尝试消费 buffer 内已有数据（池满恢复时用）。
  // 返回 false 表示 CompletePacketHandler 拒绝接收（池阻塞），调用方应暂停 Read。
  bool Feed(const uint8_t *data, size_t len);

private:
  // 在 [start, pos) 内查找下一处 EE DD 同步字。
  static size_t FindNextMagic(const uint8_t *data, size_t pos, size_t start);
  // 丢弃 buffer 前 discard_end 字节；若末尾残留半个 EE，保留以便与下一字节拼成帧头。
  void DiscardPrefix(size_t discard_end);
  // 循环解析 buffer 中已完整的包；false = 下游池满，保留当前包不丢弃。
  bool ProcessBufferedPackets();

  // 由 LidarDevice::ReadFromSerialThread 通过 SetXxxHandler 注入
  ResolvePacketLengthFn resolve_length_;
  VerifyPointCloudCrcFn verify_crc_;
  CompletePacketFn on_complete_;
  ReportExceptionFn report_exception_;

  std::vector<uint8_t> buffer_;
  size_t pos_ = 0;
};

} // namespace tanway
