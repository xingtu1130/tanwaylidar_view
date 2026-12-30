#include "ILidarAlgo.h"
#include "ILidarDevice.h"
#include "utils.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace tanway {
namespace {

class LidarAlgoStub final : public ILidarAlgo {
public:
  void Process(TWPointCloud::Points &) override {
  }
  bool UpdateAlgoParam(const std::string &) override {
    return false;
  }
  void ClearCache() override {
  }
  std::vector<std::pair<int, std::string>>
  GetCurrentAlgorithms() const override {
    return {};
  }
};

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
ILidarAlgo::Create(LidarType, const std::string &jsonConfigFile) {
  const std::string path = ResolveAlgoTablePath(jsonConfigFile);
  if (path.empty()) {
    UnifiedLog("TW_WARN",
               "ILidarAlgo::Create: SetConfigDirectory not set; algorithms "
               "disabled");
  } else {
    UnifiedLog("TW_INFO", "ILidarAlgo::Create: algo table " + path + " (stub, algorithms disabled)");
  }
  return std::unique_ptr<ILidarAlgo>(new LidarAlgoStub());
}

std::string ILidarAlgo::VersionNumber() {
  return "";
}
std::string ILidarAlgo::DebugString() {
  return "";
}

} // namespace tanway
