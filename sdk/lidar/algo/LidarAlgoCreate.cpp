#include "ILidarDevice.h"
#include "LidarAlgo.h"
#include "utils.h"

#include <memory>
#include <string>

namespace tanway {
namespace {

std::string ResolveAlgoTablePath(const std::string &jsonConfigFile) {
  if (!jsonConfigFile.empty()) {
    return jsonConfigFile;
  }
  const std::string dir = ILidarDevice::GetConfigDirectory();
  if (dir.empty()) {
    return "";
  }
  const char last = dir.back();
  if (last == '/' || last == '\\') {
    return dir + "algo_table.json";
  }
  return dir + "/algo_table.json";
}

} // namespace

std::unique_ptr<ILidarAlgo>
ILidarAlgo::Create(LidarType lidarType, const std::string &jsonConfigFile) {
  const std::string path = ResolveAlgoTablePath(jsonConfigFile);
  if (path.empty()) {
    UnifiedLog("TW_WARN",
               "ILidarAlgo::Create: SetConfigDirectory not set and no json "
               "path given; algorithms disabled");
  } else {
    UnifiedLog("TW_INFO", "ILidarAlgo::Create: algo table " + path);
  }
  return std::unique_ptr<ILidarAlgo>(new LidarAlgo(lidarType, path));
}

} // namespace tanway
