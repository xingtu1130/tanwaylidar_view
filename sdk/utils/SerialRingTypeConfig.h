#pragma once

#include "common.h"
#include "../include/json.hpp"
#include <string>

namespace tanway {

/// 线束类型查表结果（来自 serial_ring_type_config.json，编译期打进库）
struct RingTypeParams {
  std::string label;
  int frameRateHz = 0;
  int packetsPerFrame = 0;
  int verticalFOV = 0;
};

/// 解析线束表，按 LidarType + ringType 查帧率与分帧包数。
/// 默认使用内嵌 json；LoadFromFile 仅供单测 / 现网 ROS 过渡覆盖。
class SerialRingTypeConfig {
public:
  static SerialRingTypeConfig &Instance();

  /// 从指定路径加载（不作为公开交付路径；失败不回退到磁盘搜索）
  bool LoadFromFile(const std::string &path);

  bool IsLoaded() const {
    return loaded_;
  }
  const std::string &ConfigPath() const {
    return config_path_;
  }

  /// 查表；成功时填充 out 并返回 true
  bool GetRingTypeParams(LidarType lidarType, uint16_t ringType,
                         RingTypeParams &out) const;

  /// 任一型号的线束表中存在该编码，且帧率、分帧包数有效
  bool ContainsRingType(uint16_t ringType) const;

private:
  SerialRingTypeConfig();

  bool LoadFromString(const std::string &json_text, const std::string &source);

  bool loaded_ = false;
  std::string config_path_;
  nlohmann::json models_;
};

} // namespace tanway
