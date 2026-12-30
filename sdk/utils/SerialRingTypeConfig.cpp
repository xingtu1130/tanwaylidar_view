#include "SerialRingTypeConfig.h"
#include "SerialRingTypeConfigJson.h"
#include "../include/json.hpp"
#include "utils.h"
#include <fstream>
#include <sstream>

namespace tanway {

namespace {

std::string LidarTypeToConfigKey(LidarType type) {
  switch (type) {
  case LT_TW360S_16_serialPort_A2:
    return "LT_TW360S_16_serialPort_A2";
  case LT_TW360S_24_serialPort_B:
  case LT_TW360S_24_ETH:
    return "LT_TW360S_24_serialPort_B";
  default:
    return {};
  }
}

} // namespace

SerialRingTypeConfig &SerialRingTypeConfig::Instance() {
  static SerialRingTypeConfig instance;
  return instance;
}

SerialRingTypeConfig::SerialRingTypeConfig() {
  if (LoadFromString(kSerialRingTypeConfigJson, "<builtin>")) {
    UnifiedLog("TW_INFO", "RingTypeConfig loaded built-in table");
  } else {
    UnifiedLog("TW_ERR", "RingTypeConfig: built-in table parse failed");
  }
}

bool SerialRingTypeConfig::LoadFromString(const std::string &json_text,
                                          const std::string &source) {
  try {
    nlohmann::json root = nlohmann::json::parse(json_text);
    if (!root.contains("models") || !root["models"].is_object()) {
      UnifiedLog("TW_ERR", "SerialRingTypeConfig: missing models in " + source);
      return false;
    }
    models_ = std::move(root["models"]);
    config_path_ = source;
    loaded_ = true;
    return true;
  } catch (const std::exception &e) {
    UnifiedLog("TW_ERR",
               std::string("SerialRingTypeConfig: parse failed (") + source + "): " + e.what());
    return false;
  }
}

bool SerialRingTypeConfig::LoadFromFile(const std::string &path) {
  std::ifstream file(path);
  if (!file) {
    return false;
  }
  std::ostringstream oss;
  oss << file.rdbuf();
  return LoadFromString(oss.str(), path);
}

bool SerialRingTypeConfig::GetRingTypeParams(LidarType lidarType,
                                             uint16_t ringType,
                                             RingTypeParams &out) const {
  out = RingTypeParams{};
  if (!loaded_) {
    return false;
  }

  const std::string modelKey = LidarTypeToConfigKey(lidarType);
  if (modelKey.empty() || !models_.contains(modelKey)) {
    return false;
  }

  try {
    const auto &ringTypes = models_.at(modelKey).at("ringTypes");
    const auto &entry = ringTypes.at(std::to_string(ringType));
    out.label = entry.value("label", "");
    out.frameRateHz = entry.value("frameRateHz", 0);
    out.packetsPerFrame = entry.value("packetsPerFrame", 0);
    out.verticalFOV = entry.value("verticalFOV", 0);
    return out.frameRateHz > 0 && out.packetsPerFrame > 0;
  } catch (const std::exception &) {
    UnifiedLog("TW_ERR", "SerialRingTypeConfig: unknown ringType=" + std::to_string(ringType) + " for " + modelKey);
    return false;
  }
}

bool SerialRingTypeConfig::ContainsRingType(uint16_t ringType) const {
  if (!loaded_ || !models_.is_object()) {
    return false;
  }
  const std::string key = std::to_string(static_cast<unsigned>(ringType));
  for (const auto &model : models_.items()) {
    const auto &value = model.value();
    if (!value.is_object() || !value.contains("ringTypes") ||
        !value["ringTypes"].is_object() || !value["ringTypes"].contains(key)) {
      continue;
    }
    const auto &entry = value["ringTypes"][key];
    if (entry.value("frameRateHz", 0) > 0 &&
        entry.value("packetsPerFrame", 0) > 0) {
      return true;
    }
  }
  return false;
}

bool IsKnownSerialWorkParamsRingType(uint8_t ringType) {
  return SerialRingTypeConfig::Instance().ContainsRingType(ringType);
}

} // namespace tanway
