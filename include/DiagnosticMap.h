// ROS wrapper copy. Keep aligned with sdk/utils/DiagnosticMap.h.
#ifndef DIAGNOSTIC_MAP_H
#define DIAGNOSTIC_MAP_H

#include <cstdint>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>

namespace DiagnosticMaps {

constexpr uint8_t DIAG_PROFILE_TW360 = 0;
constexpr uint8_t DIAG_PROFILE_S360 = 1;

constexpr int DIAG_COUNT_TW360 = 64;
constexpr int DIAG_COUNT_S360 = 32;

inline bool IsS360SerialLidarType(int lidarType) {
  return lidarType == 30 || lidarType == 31;
}

inline uint8_t DiagProfileFromLidarType(int lidarType) {
  // 32 是网口 S24-ETH，不是串口型号，但 DIF 诊断位与 S360/S24 相同。
  if (IsS360SerialLidarType(lidarType) || lidarType == 32)
    return DIAG_PROFILE_S360;
  return DIAG_PROFILE_TW360;
}

inline int DiagCountFromProfile(uint8_t profile) {
  return profile == DIAG_PROFILE_S360 ? DIAG_COUNT_S360 : DIAG_COUNT_TW360;
}

enum DiagSeverity : uint8_t {
  DIAG_SEVERITY_NONE = 0,
  DIAG_SEVERITY_WARNING,
  DIAG_SEVERITY_ERROR,
  DIAG_SEVERITY_FATAL,
  DIAG_SEVERITY_NORMAL,
};

struct DiagMapEntry {
  const char *name;
  DiagSeverity severity;
};

inline const char *DiagSeverityLabel(DiagSeverity s) {
  switch (s) {
  case DIAG_SEVERITY_WARNING:
    return "WARNING";
  case DIAG_SEVERITY_ERROR:
    return "ERROR";
  case DIAG_SEVERITY_FATAL:
    return "FATAL";
  case DIAG_SEVERITY_NORMAL:
    return "NORMAL";
  default:
    return nullptr;
  }
}

inline std::string BuildDiagLabel(int idx, const DiagMapEntry &entry,
                                  bool isFault) {
  std::ostringstream oss;
  oss << "[" << idx << "] ";
  if (!isFault) {
    oss << "NORMAL: " << entry.name;
  } else {
    const char *level = DiagSeverityLabel(entry.severity);
    if (level)
      oss << level << ": " << entry.name;
    else
      oss << "ABNORMAL: " << entry.name;
  }
  return oss.str();
}

const std::map<int, std::string> LIDAR_TYPE_TW360_DIAG_MAP = {
  {63, "[63] WARNING: DEM_EVENT_Motor_High_Speed_Warn"},
  {58, "[58] FATAL: DEM_EVENT_Code_Plate_Abnormal"},
  {57, "[57] ERROR: DEM_EVENT_Motor_Speed_Abnormal"},
  {56, "[56] WARNING: DEM_EVENT_Motor_Low_Speed_Warn"},
  {54, "[54] FATAL: DEM_EVENT_Laser_Charge_Abnormal"},
  {53, "[53] ERROR: DEM_EVENT_Laser_Charge_Temp_Abnormal"},
  {52, "[52] FATAL: DEM_EVENT_Laser_Discharge_Abnormal"},
  {50, "[50] ERROR: DEM_EVENT_Spad_Nhv_Abnormal"},
  {47, "[47] ERROR: DEM_EVENT_Imu_Temp_Abnormal"},
  {46, "[46] WARNING: DEM_EVENT_Env_Temp_Warn"},
  {45, "[45] ERROR: DEM_EVENT_Env_Temp_Error"},
  {44, "[44] FATAL: DEM_EVENT_Env_Temp_Fatal"},
  {42, "[42] ERROR: DEM_EVENT_Laser1_Temp_Abnormal"},
  {40, "[40] ERROR: DEM_EVENT_Spad_Temp_Abnormal"},
  {38, "[38] FATAL: DEM_EVENT_Spad_Work_Abnormal"},
  {25, "[25] FATAL: DEM_EVENT_Ram_Rw_Abnormal"},
  {21, "[21] WARNING: DEM_EVENT_Com_Eth_Abnormal"},
  {20, "[20] WARNING: DEM_EVENT_Up_No_Light_Com"},
  {19, "[19] WARNING: DEM_EVENT_Light_Com_Error_Code"},
  {18, "[18] FATAL: DEM_EVENT_Down_No_Light_Com"},
  {17, "[17] ERROR: DEM_EVENT_Imu_Com_Abnormal"},
  {13, "[13] FATAL: DEM_EVENT_Internel_Cali_Abnormal"},
  {9, "[9] WARNING: DEM_EVENT_12V_Current_Abnormal"},
  {8, "[8] FATAL: DEM_EVENT_12V_Voltage_Abnormal"},
  {5, "[5] WARNING: DEM_EVENT_Time_Sync_Abnormal"},
  {3, "[3] ERROR: DEM_EVENT_Device_Power_Abnormal"},
  {1, "[1] ERROR: DEM_EVENT_Device_Init_Abnormal"}};

// 未列入映射的索引（如 2、30）输出时跳过
const std::map<int, DiagMapEntry> LIDAR_TYPE_S360_DIAG_MAP = {
  {29, {"Optical Window Near-Field Point Count", DIAG_SEVERITY_NORMAL}},
  {28, {"Frame Rate Fault", DIAG_SEVERITY_ERROR}},
  {27, {"Scan Module Status Fault", DIAG_SEVERITY_FATAL}},
  {26, {"Scan Module Rotation Speed Fault", DIAG_SEVERITY_ERROR}},
  {25, {"Scan Module Low Speed Warning", DIAG_SEVERITY_WARNING}},
  {24, {"Scan Module High Speed Warning", DIAG_SEVERITY_WARNING}},
  {23, {"IMU Temperature", DIAG_SEVERITY_ERROR}},
  {22, {"Ambient Temperature Elevated", DIAG_SEVERITY_WARNING}},
  {21, {"Ambient Temperature High", DIAG_SEVERITY_ERROR}},
  {20, {"Ambient Temperature Fault", DIAG_SEVERITY_FATAL}},
  {19, {"Sensor 1 Temperature Fault", DIAG_SEVERITY_ERROR}},
  {18, {"Sensor 2 Temperature Fault", DIAG_SEVERITY_ERROR}},
  {17, {"Sensor 2 Operation Fault", DIAG_SEVERITY_FATAL}},
  {16, {"Sensor 1 Operation Fault", DIAG_SEVERITY_ERROR}},
  {15, {"Power Supply 1 Current Fault", DIAG_SEVERITY_ERROR}},
  {14, {"Data Transmission Module 1", DIAG_SEVERITY_FATAL}},
  {13, {"Data Transmission Module 2 Bit Error Rate", DIAG_SEVERITY_WARNING}},
  {12, {"Data Transmission Module 2", DIAG_SEVERITY_FATAL}},
  {11, {"IMU Fault", DIAG_SEVERITY_ERROR}},
  {10, {"Power Supply 1 Voltage Fault", DIAG_SEVERITY_ERROR}},
  {9, {"FLASH Parameter Read/Write Fault", DIAG_SEVERITY_FATAL}},
  {8, {"Internal Calibration Data Fault", DIAG_SEVERITY_FATAL}},
  {7, {"GPS Time Synchronization Fault", DIAG_SEVERITY_WARNING}},
  {6, {"GPS Time Sync Accuracy Fault", DIAG_SEVERITY_WARNING}},
  {5, {"Phase Lock Fault", DIAG_SEVERITY_WARNING}},
  {4, {"Sensor 1 Operating Current Fault", DIAG_SEVERITY_WARNING}},
  {3, {"Supply Voltage Fault", DIAG_SEVERITY_FATAL}},
  {1, {"Device Firmware Fault", DIAG_SEVERITY_ERROR}},
  {0, {"Main Controller Chip Temperature Fault", DIAG_SEVERITY_ERROR}},
};

inline std::string FormatS360DiagLine(int idx, bool isFault, float value) {
  auto it = LIDAR_TYPE_S360_DIAG_MAP.find(idx);
  if (it == LIDAR_TYPE_S360_DIAG_MAP.end())
    return "";
  const DiagMapEntry &entry = it->second;
  if (entry.name == nullptr || entry.name[0] == '\0')
    return "";
  std::ostringstream oss;
  oss << "  - " << BuildDiagLabel(idx, entry, isFault) << " [Value: "
      << std::fixed << std::setprecision(2) << value << "]\n";
  return oss.str();
}

} // namespace DiagnosticMaps

#endif // DIAGNOSTIC_MAP_H
