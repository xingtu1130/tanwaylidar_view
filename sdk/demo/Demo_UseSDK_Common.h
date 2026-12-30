#pragma once

#include "ILidarDevice.h"

#include <string>

namespace tanway {

// 嵌入 MainNode 时的通用列：DIF、外部版本。独立程序里，未列出的型号只输出点云。
int RunCommonDemo(ILidarDevice &lidar);

// 下面几个入口按型号跑对应的接口清单。型号不对时跳过，设备继续出点云。
int RunS24Demo(ILidarDevice &lidar);
int RunS360Demo(ILidarDevice &lidar);
int RunTW360Demo(ILidarDevice &lidar);
int RunScope128Demo(ILidarDevice &lidar);
int RunScopeXDemo(ILidarDevice &lidar);

// 独立程序共用的点云回调。进程内只有一份。
ILidarObserver &DemoObserver();

// lidar_config.json。串口字段只在串口型号上使用。
struct DemoConfig {
  std::string lidar_mode = "on-line";
  std::string lidar_type_name = "LT_Duetto";
  LidarType lidar_type = LT_Duetto;
  std::string lidar_ip = "192.168.111.51";
  std::string host_ip = "192.168.111.204";
  int data_port = 5600;
  int dif_port = 5700;
  int imu_port = 5900;
  int lidar_id = 0;
  std::string pcap_path = "test.pcap";
  bool need_replay = true;
  std::string serial_data_port = "/dev/ttyUSB0";
  int serial_data_baud = 6000000;
  std::string serial_control_port = "/dev/ttyUSB1";
  int serial_control_baud = 2000000;
  // 是否有两个物理串口。false 时只用数据口，并忽略 pcf_dual_port。
  bool serial_dual_port = false;
  // serial_dual_port 为 true 时生效：点云是否从数据口和配置口两路发送。
  bool pcf_dual_port = false;
  bool ota_enabled = false;
  std::string firmware_path = "/path/to/your/firmware.bin";
  bool algo_enabled = true;
  std::string algo_table_path = "../config/algo_table.json";
};

bool LoadDemoConfig(const std::string &path, DemoConfig *cfg);

// 读配置、打印本次要做的事、启动、执行 run_demo，然后一直输出点云。
// argv[1] 可改配置路径。
int RunConfigDemoMain(int argc, char **argv, int (*run_demo)(ILidarDevice &));

} // namespace tanway
