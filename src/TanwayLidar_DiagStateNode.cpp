/************************************************
 *  Copyright (C) 2023 Tanway Technology Co., Ltd
 *  License:　BSD 3-Clause License
 *
 *  Created on: 16-09-2023
 *  Edited on: 22-06-2026
 *  Author: LHB

 *  Node for Tanway 3D LIDARs Diagnostic State
**************************************************/

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <ros/console.h>
#include "LaunchConfig.h"
#include "tanwaylidar_view/DiagState.h"
#include "tanwaylidar_view/DIFString.h"
#include "DiagnosticMap.h"

namespace {
int TwoHextoInt(unsigned char high, unsigned char low) {
  int addr = low & 0xFF;
  addr |= ((high << 8) & 0XFF00);
  return addr;
}
unsigned int FourHexToInt(unsigned char high, unsigned char highmiddle,
                          unsigned char middle, unsigned char low) {
  unsigned int addr = low & 0xFF;
  addr |= ((middle << 8) & 0xFF00);
  addr |= ((highmiddle << 16) & 0xFF0000);
  addr |= ((high << 24) & 0xFF000000);
  return addr;
}
} // namespace

ros::Publisher diagPublisher;
std::string difTopic;
std::string diagTopic;
std::string log_level;
std::string log_file;
bool log_start;
int log_size;
int log_number;

void difCallback(const tanwaylidar_view::DIFString::ConstPtr &msg) {
  const char *dif = msg->dif_packet.c_str();
  const bool isS360 =
    msg->diag_profile == DiagnosticMaps::DIAG_PROFILE_S360;
  const int diagCount = msg->diag_count > 0 ? static_cast<int>(msg->diag_count) : DiagnosticMaps::DiagCountFromProfile(msg->diag_profile);
  if (static_cast<int>(msg->diag_status.size()) < diagCount || static_cast<int>(msg->diag_values.size()) < diagCount) {
    ROS_WARN_THROTTLE(5.0,
                      "DIFString diag arrays shorter than diag_count (%d)",
                      diagCount);
    return;
  }

  uint32_t lidarNumber = 0;
  uint32_t psVersion = 0;
  uint32_t plVersion = 0;
  uint32_t kernalVersion = 0;
  uint32_t protocolVersion = 0;
  uint32_t workMode = 0;
  uint32_t workStatus = 0;
  uint64_t errorCode = 0;
  uint32_t lidarBatchNumber = 0;
  uint32_t occludedNumber = 0;
  uint32_t timeSyncState = 0;

  if (isS360) {
    lidarNumber = FourHexToInt(dif[21], dif[22], dif[23], dif[24]);
    psVersion = (static_cast<uint8_t>(dif[25]) << 16) | (static_cast<uint8_t>(dif[26]) << 8) | static_cast<uint8_t>(dif[27]);
    plVersion = (static_cast<uint8_t>(dif[28]) << 16) | (static_cast<uint8_t>(dif[29]) << 8) | static_cast<uint8_t>(dif[30]);
    workMode = static_cast<uint8_t>(dif[33]);
    workStatus = static_cast<uint8_t>(dif[34]);
    occludedNumber = TwoHextoInt(dif[42], dif[43]);

    memcpy(&errorCode, dif + 36, 4);

  } else {
    int lidarType = static_cast<unsigned char>(dif[11]);
    lidarBatchNumber = static_cast<unsigned char>(dif[10]);
    lidarNumber = FourHexToInt(dif[12], dif[13], dif[14], dif[15]);
    psVersion = (dif[17] << 16) | (dif[18] << 8) | dif[19];
    plVersion = (dif[21] << 16) | (dif[22] << 8) | dif[23];
    kernalVersion = (dif[25] << 16) | (dif[26] << 8) | dif[27];
    protocolVersion = (dif[28] << 8) | dif[29];
    workMode = dif[32];
    workStatus = dif[33];

    struct hwcode {
      unsigned int low = 0x00;
      unsigned int high = 0x00;
    };
    struct hwcode s;
    s.low |= (dif[391] & 0x000000ff);
    s.low |= ((dif[390] << 8) & 0x0000ff00);
    s.low |= ((dif[389] << 16) & 0x00ff0000);
    s.low |= ((dif[388] << 24) & 0xff000000);
    s.high |= (dif[387] & 0x000000ff);
    s.high |= ((dif[386] << 8) & 0x0000ff00);
    s.high |= ((dif[385] << 16) & 0x00ff0000);
    s.high |= ((dif[384] << 24) & 0xff000000);

    if (lidarType == 10) {
      memcpy(&errorCode, dif + 882, 8);
    } else {
      errorCode |= s.high;
      errorCode = errorCode << 32;
      errorCode |= s.low;
    }
    timeSyncState = (s.low & 0x20) >> 5;
    occludedNumber = TwoHextoInt(dif[508 + 34], dif[508 + 35]);
  }

  tanwaylidar_view::DiagState diag;
  diag.header.stamp = msg->header.stamp;
  diag.header.frame_id = msg->header.frame_id;
  diag.device_code = lidarNumber;
  diag.ps_version = psVersion;
  diag.pl_version = plVersion;
  diag.kernal_version = kernalVersion;
  diag.protocol_version = protocolVersion;
  diag.work_mode = workMode;
  diag.running_state = workStatus;
  diag.time_sync_state = timeSyncState;
  diag.error_code = errorCode;
  diag.reserved1 = lidarBatchNumber;
  diag.reserved2 = occludedNumber;

  std::vector<std::string> messages;
  std::map<int, std::string> indexedMessages;
  std::map<int, double> diagstateValues;

  for (int idx = diagCount - 1; idx >= 0; --idx) {
    if (msg->diag_status[idx] == 0) {
      continue;
    }

    std::string message;
    if (isS360) {
      auto it = DiagnosticMaps::LIDAR_TYPE_S360_DIAG_MAP.find(idx);
      if (it == DiagnosticMaps::LIDAR_TYPE_S360_DIAG_MAP.end()) {
        continue;
      }
      message = DiagnosticMaps::BuildDiagLabel(idx, it->second, true);
    } else {
      auto it = DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.find(idx);
      if (it == DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.end()) {
        continue;
      }
      message = it->second;
    }

    messages.push_back(message);
    diagstateValues[idx] = msg->diag_values[idx];
    indexedMessages[idx] = message;
  }
  diag.diag_messages = messages;

  std::ostringstream oss;
  oss << "Work Mode:" << workMode;
  oss << "\nDiagnostic bits: ";
  for (int i = 0; i < diagCount / 8; ++i) {
    for (int j = 0; j < 8; ++j) {
      const int diag_out_idx = (diagCount - 1) - (i * 8 + j);
      oss << (msg->diag_status[diag_out_idx] ? '1' : '0');
    }
    oss << " ";
  }

  if (!indexedMessages.empty()) {
    oss << "\nDiagnostic messages and values:\n";
    for (const auto &entry : indexedMessages) {
      const int index = entry.first;
      oss << "  - " << entry.second << " [Value: " << std::fixed
          << std::setprecision(2) << diagstateValues[index] << "]\n";
    }
  } else {
    oss << "\nNo diagnostic messages.";
  }

  // ROS_INFO("%s", oss.str().c_str());

  diagPublisher.publish(diag);
}

int main(int argc, char **argv) {
  ros::Subscriber rosSubscriber;
  ros::init(argc, argv, "tanwaylidarview_dif");
  ros::NodeHandle nd("~");

  nd.param<std::string>("topic_diag", diagTopic, "/tanwaylidar_diagstate");
  nd.param<std::string>("topic_dif", difTopic, "/tanwaylidar_dif");

  nd.param<std::string>("LogLevel", log_level, "INFO");
  nd.param<std::string>("LogFileName", log_file, "/yourpath/diagstate.log");
  nd.param<int>("LogSize", log_size, 1024 * 1024 * 10);
  nd.param<int>("LogNumber", log_number, 5);
  nd.param<bool>("StartLog", log_start, false);

  if (log_start) {
    if (log_file.find('.') == std::string::npos) {
      // 确保路径以分隔符结尾
      if (log_file.back() != '/' && log_file.back() != '\\') {
        log_file += "/";
      }
      // 添加默认日志文件名
      log_file += "diagstate.log";
    }
    ROS_INFO("DiagState file log requested: %s (use ROS logging)",
             log_file.c_str());
  }

  rosSubscriber = nd.subscribe<tanwaylidar_view::DIFString>(difTopic, 1, &difCallback);
  diagPublisher = nd.advertise<tanwaylidar_view::DiagState>(diagTopic, 1);
  ros::Rate loop_rate(10);
  while (ros::ok()) {
    loop_rate.sleep();
    ros::spinOnce();
  }

  return 0;
}
