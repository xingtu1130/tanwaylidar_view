#include "IDemo.h"
#include "DemoSteps.h"
#include <thread>
#include <iostream>

namespace tanway {

const char *DemoUseSDKS24::Name() const {
  return "S24";
}

int DemoUseSDKS24::Run(ILidarDevice &lidar) {
  const bool ethernet = lidar.GetLidarType() == LT_TW360S_24_ETH;
  DemoReport report;
  DemoState state;
  if (ethernet) {
    std::cout << "---------- API checklist: S24 Ethernet ----------" << std::endl;
    if (!DemoQueryDif(lidar, &report, &state)) {
      return report.Finish();
    }
    DemoQueryExternalVersion(lidar, &report);
    DemoQueryInternalVersion(lidar, &report);
    DemoQuerySn(lidar, &report);
    DemoQueryWorkMode(lidar, &report);
    DemoQueryTemperature(lidar, &report);
    DemoQueryDiag(lidar, &report);
    DemoQueryNetwork(lidar, &report);
    DemoQueryProtocol(lidar, &report);
    DemoQueryExtrinsic(lidar, &report, &state);
    DemoQueryRing(lidar, &report, &state);
    DemoQueryHardwareVersion(lidar, &report);
    // DemoQueryWorkParams(lidar, &report);
    DemoSetExtrinsic(lidar, &report, &state);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    DemoSetRing(lidar, &report, &state);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    DemoSetWorkMode(lidar, &report);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    DemoRunOta(lidar, &report);
    return report.Finish();
  }

  std::cout << "---------- API checklist: S24 serial ----------" << std::endl;
  // 配置口交互不读 DIF，并且放在 DIF 查询前面，避免占满上电后的配置窗口。
  if (!DemoDifAfterSerialConfig()) {
    DemoQuerySn(lidar, &report);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    // DemoQueryExtrinsic(lidar, &report, &state);
    // DemoQueryWorkParams(lidar, &report);
    // DemoSetExtrinsic(lidar, &report, &state, false);
    // DemoSetWorkMode(lidar, &report);
    DemoRunOta(lidar, &report);
    // DemoSetRing(lidar, &report, &state, false);
  }
  if (DemoSerialConfigWindow()) {
    return report.Finish();
  }
  if (!DemoQueryDif(lidar, &report, &state)) {
    return report.Finish();
  }
  DemoQueryExternalVersion(lidar, &report);
  DemoQueryInternalVersion(lidar, &report);
  DemoQueryWorkMode(lidar, &report);
  DemoQueryTemperature(lidar, &report);
  DemoQueryDiag(lidar, &report);
  DemoQueryProtocol(lidar, &report);
  DemoQueryRing(lidar, &report, &state);
  DemoQueryHardwareVersion(lidar, &report);
  return report.Finish();
}

const char *DemoUseSDKS360::Name() const {
  return "S360";
}

int DemoUseSDKS360::Run(ILidarDevice &lidar) {
  DemoReport report;
  DemoState state;
  std::cout << "---------- API checklist: S360 ----------" << std::endl;
  if (!DemoQueryDif(lidar, &report, &state)) {
    return report.Finish();
  }
  DemoQueryExternalVersion(lidar, &report);
  DemoQueryInternalVersion(lidar, &report);
  DemoQuerySn(lidar, &report);
  DemoQueryWorkMode(lidar, &report);
  DemoQueryTemperature(lidar, &report);
  DemoQueryDiag(lidar, &report);
  DemoQueryProtocol(lidar, &report);
  DemoQueryExtrinsic(lidar, &report, &state);
  DemoQueryRing(lidar, &report, &state);
  DemoQueryWorkParams(lidar, &report);
  DemoSetExtrinsic(lidar, &report, &state);
  DemoSetRing(lidar, &report, &state);
  DemoSetWorkMode(lidar, &report);
  DemoRunOta(lidar, &report);
  DemoQueryHardwareVersion(lidar, &report);
  return report.Finish();
}

const char *DemoUseSDKTW360::Name() const {
  return "TW360";
}

int DemoUseSDKTW360::Run(ILidarDevice &lidar) {
  DemoReport report;
  DemoState state;
  std::cout << "---------- API checklist: TW360 ----------" << std::endl;
  if (!DemoQueryDif(lidar, &report, &state)) {
    return report.Finish();
  }
  DemoQueryExternalVersion(lidar, &report);
  DemoQuerySn(lidar, &report);
  DemoQueryWorkMode(lidar, &report);
  DemoQueryTemperature(lidar, &report);
  DemoQueryDiag(lidar, &report);
  DemoQueryNetwork(lidar, &report);
  DemoQueryProtocol(lidar, &report);
  DemoQueryExtrinsic(lidar, &report, &state);
  DemoQueryWorkParams(lidar, &report);
  DemoSetExtrinsic(lidar, &report, &state);
  DemoSetWorkMode(lidar, &report);
  DemoSetNetwork(lidar, &report);
  DemoSetRegister(lidar, &report);
  DemoRunOta(lidar, &report);
  DemoQueryHardwareVersion(lidar, &report);
  return report.Finish();
}

const char *DemoUseSDKScope128::Name() const {
  return "Scope128/S";
}

int DemoUseSDKScope128::Run(ILidarDevice &lidar) {
  DemoReport report;
  DemoState state;
  std::cout << "---------- API checklist: Scope128/S ----------" << std::endl;
  if (!DemoQueryDif(lidar, &report, &state)) {
    return report.Finish();
  }
  DemoQueryExternalVersion(lidar, &report);
  DemoQueryProtocol(lidar, &report);
  DemoRunOta(lidar, &report);
  return report.Finish();
}

const char *DemoUseSDKScopeX::Name() const {
  return "ScopeX2";
}

int DemoUseSDKScopeX::Run(ILidarDevice &lidar) {
  DemoReport report;
  DemoState state;
  std::cout << "---------- API checklist: ScopeX2 ----------" << std::endl;
  if (!DemoQueryDif(lidar, &report, &state)) {
    return report.Finish();
  }
  DemoQueryExternalVersion(lidar, &report);
  DemoQuerySn(lidar, &report);
  DemoQueryWorkMode(lidar, &report);
  DemoQueryNetwork(lidar, &report);
  DemoQueryProtocol(lidar, &report);
  // DemoSetWorkMode(lidar, &report);
  // std::this_thread::sleep_for(std::chrono::milliseconds(500));
  // DemoSetNetwork(lidar, &report);
  // std::this_thread::sleep_for(std::chrono::milliseconds(500));
  DemoRunOta(lidar, &report);
  return report.Finish();
}

std::unique_ptr<IDemo> CreateDemo(LidarType type) {
  switch (type) {
  case LT_TW360S_24_serialPort_B:
  case LT_TW360S_24_ETH:
    return std::make_unique<DemoUseSDKS24>();
  case LT_TW360S_16_serialPort_A2:
    return std::make_unique<DemoUseSDKS360>();
  case LT_TW360:
    return std::make_unique<DemoUseSDKTW360>();
  case LT_Scope128:
  case LT_Scope128S:
    return std::make_unique<DemoUseSDKScope128>();
  case LT_ScopeX:
    return std::make_unique<DemoUseSDKScopeX>();
  default:
    return nullptr;
  }
}

int RunS24Demo(ILidarDevice &lidar) {
  const LidarType type = lidar.GetLidarType();
  if (type != LT_TW360S_24_ETH && type != LT_TW360S_24_serialPort_B) {
    std::cout << "[S24] this lidar is not serial S24 or S24 Ethernet, skip the checklist"
              << std::endl;
    return 0;
  }
  return DemoUseSDKS24().Run(lidar);
}

int RunS360Demo(ILidarDevice &lidar) {
  if (lidar.GetLidarType() != LT_TW360S_16_serialPort_A2) {
    std::cout << "[S360] this lidar is not S360, skip the checklist" << std::endl;
    return 0;
  }
  return DemoUseSDKS360().Run(lidar);
}

int RunTW360Demo(ILidarDevice &lidar) {
  if (lidar.GetLidarType() != LT_TW360) {
    std::cout << "[TW360] this lidar is not TW360, skip the checklist" << std::endl;
    return 0;
  }
  return DemoUseSDKTW360().Run(lidar);
}

int RunScope128Demo(ILidarDevice &lidar) {
  const LidarType type = lidar.GetLidarType();
  if (type != LT_Scope128 && type != LT_Scope128S) {
    std::cout << "[Scope128] this lidar is not Scope128 or Scope128S, skip the checklist"
              << std::endl;
    return 0;
  }
  return DemoUseSDKScope128().Run(lidar);
}

int RunScopeXDemo(ILidarDevice &lidar) {
  if (lidar.GetLidarType() != LT_ScopeX) {
    std::cout << "[ScopeX2] this lidar is not ScopeX2, skip the checklist" << std::endl;
    return 0;
  }
  return DemoUseSDKScopeX().Run(lidar);
}

} // namespace tanway
