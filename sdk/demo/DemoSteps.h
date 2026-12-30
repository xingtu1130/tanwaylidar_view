#pragma once

#include "ILidarDevice.h"

#include <map>
#include <string>

namespace tanway {

class DemoReport {
public:
  void Add(const char *name, bool ok);
  int Finish();

private:
  std::map<std::string, bool> items_;
};

struct DemoState {
  bool dif_ready = false;
  ExtrinsicParams extrinsic{};
  bool extrinsic_ok = false;
  uint16_t ring_type = 0xFFFF;
  bool ring_ok = false;
};

void DemoBeginChecklist(const char *name);
// 串口上电后的 8 秒配置窗口。这段时间配置口可用，雷达不输出 DIF。
bool DemoSerialConfigWindow();
// 配置窗口结束并 Start 之后，补做 S24 串口里依赖 DIF 的查询。
bool DemoDifAfterSerialConfig();
// DIF 未就绪时返回 false，调用方停止后续步骤。配置窗口内返回 true，继续控制命令。
bool DemoQueryDif(ILidarDevice &lidar, DemoReport *report, DemoState *state);
void DemoQueryExternalVersion(ILidarDevice &lidar, DemoReport *report);
void DemoQueryInternalVersion(ILidarDevice &lidar, DemoReport *report);
void DemoQuerySn(ILidarDevice &lidar, DemoReport *report);
void DemoQueryWorkMode(ILidarDevice &lidar, DemoReport *report);
void DemoQueryTemperature(ILidarDevice &lidar, DemoReport *report);
void DemoQueryDiag(ILidarDevice &lidar, DemoReport *report);
void DemoQueryNetwork(ILidarDevice &lidar, DemoReport *report);
void DemoQueryProtocol(ILidarDevice &lidar, DemoReport *report);
void DemoQueryExtrinsic(ILidarDevice &lidar, DemoReport *report, DemoState *state);
void DemoQueryRing(ILidarDevice &lidar, DemoReport *report, DemoState *state);
void DemoQueryWorkParams(ILidarDevice &lidar, DemoReport *report);
// wait_dif 为 false 时，设置完成后不再等 DIF。配置口命令本身不依赖 DIF。
void DemoSetExtrinsic(ILidarDevice &lidar, DemoReport *report, DemoState *state,
                      bool wait_dif = true);
// wait_dif 为 true 时，RESET 后等待 11 秒，再 QueryLidarRingType 回读并比对线数。
void DemoSetRing(ILidarDevice &lidar, DemoReport *report, DemoState *state,
                 bool wait_dif = true);
void DemoSetWorkMode(ILidarDevice &lidar, DemoReport *report);
void DemoSetNetwork(ILidarDevice &lidar, DemoReport *report);
void DemoSetRegister(ILidarDevice &lidar, DemoReport *report);
void DemoRunOta(ILidarDevice &lidar, DemoReport *report);
void DemoQueryHardwareVersion(ILidarDevice &lidar, DemoReport *report);

} // namespace tanway
