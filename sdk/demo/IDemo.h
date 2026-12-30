#pragma once

#include "ILidarDevice.h"

#include <memory>

namespace tanway {

// 一个型号的演示步骤。连接、串口和 OTA 由 lidar_config.json 决定，不在这里配置。
class IDemo {
public:
  virtual ~IDemo() = default;
  virtual const char *Name() const = 0;
  virtual int Run(ILidarDevice &lidar) = 0;
};

// 列出的型号返回对应演示。其他型号返回空，入口只输出点云。
std::unique_ptr<IDemo> CreateDemo(LidarType type);

class DemoUseSDKS24 : public IDemo {
public:
  const char *Name() const override;
  int Run(ILidarDevice &lidar) override;
};

class DemoUseSDKS360 : public IDemo {
public:
  const char *Name() const override;
  int Run(ILidarDevice &lidar) override;
};

class DemoUseSDKTW360 : public IDemo {
public:
  const char *Name() const override;
  int Run(ILidarDevice &lidar) override;
};

class DemoUseSDKScope128 : public IDemo {
public:
  const char *Name() const override;
  int Run(ILidarDevice &lidar) override;
};

class DemoUseSDKScopeX : public IDemo {
public:
  const char *Name() const override;
  int Run(ILidarDevice &lidar) override;
};

} // namespace tanway
