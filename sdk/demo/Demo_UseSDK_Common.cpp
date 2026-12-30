#include "Demo_UseSDK_Common.h"
#include "DemoSteps.h"
#include "IDemo.h"
#include "ILidarAlgo.h"

#include "json.hpp"
#include "spdlogger_init.h"

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace tanway {
namespace {

bool WaitForDif(ILidarDevice &lidar, int timeout_ms) {
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (lidar.QueryDIFInitStatus()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  return false;
}

class DemoPointCloudObserver : public ILidarObserver {
public:
  void OnPointCloud(const LidarInfo &, const UserPointCloud &pointCloud) override {
    std::cout << "timestamp: " << pointCloud.height
              << " ,width: " << pointCloud.header.stamp
              << " ,height: " << pointCloud.height
              << " ,point cloud size: " << pointCloud.points.size() << std::endl;
  }
  void OnIMU(const LidarInfo &, const IMUData &) override {
  }
  void OnException(const LidarInfo &, const Exception &e) override {
    if (e.GetErrorCode() > 0) {
      std::cerr << "[Error Code]: " << e.GetErrorCode() << " -> " << e.ToString()
                << std::endl;
    }
    if (e.GetTipsCode() > 0) {
      std::cout << "[Tips Code]: " << e.GetTipsCode() << " -> " << e.ToString()
                << std::endl;
    }
  }
  void OnDeviceInfoFrame(const LidarInfo &, const DeviceInfoFrame &) override {
  }
  void OnParsePcapProcess(const LidarInfo &, int, uint64_t, uint64_t) override {
  }
#ifdef __linux__
  void OnRawPacket(const UDPPackage::Ptr &udp) override {
    std::cout << "udp_length:" << udp->m_length << std::endl;
  }
#endif
#ifdef _WIN32
  void OnDiagLog(const std::string &) override {
  }
#endif
};

} // namespace

ILidarObserver &DemoObserver() {
  static DemoPointCloudObserver observer;
  return observer;
}

namespace {

struct DemoOtaSetting {
  bool from_config = false;
  bool enabled = false;
  std::string firmware_path;
};

DemoOtaSetting g_demo_ota;
bool g_serial_config_window = false;
bool g_dif_after_serial_config = false;

bool FirmwareFileReady(const std::string &path) {
  std::ifstream in(path);
  return static_cast<bool>(in);
}

bool RunDemoOta(ILidarDevice &lidar) {
  std::string path;
  if (g_demo_ota.from_config) {
    if (!g_demo_ota.enabled) {
      std::cout << "[OTA] ota_config.enabled is false, skip update and keep outputting point clouds"
                << std::endl;
      return true;
    }
    path = g_demo_ota.firmware_path;
    if (!FirmwareFileReady(path)) {
      std::cout << "[OTA] firmware not found: " << path << std::endl;
      return false;
    }
  } else {
    // 使用 MainNode 路径启动就会走该路径
    path = "/path/your/SCP128_SE_FPGA_V0.0.0.45_MCU_V0.0.0.45.bin";
    if (!FirmwareFileReady(path)) {
      std::cout << "[OTA] firmware not found: " << path << std::endl;
      return false;
    }
  }
  const LidarType type = lidar.GetLidarType();
  int ret = -1;
  if (type == LT_Scope128 || type == LT_Scope128S || type == LT_ScopeX) {
    const char *key = std::getenv("TANWAY_OTA_PRIVATE_KEY");
    const char *extract = std::getenv("TANWAY_OTA_EXTRACT_DIR");
    ret = lidar.StartUpdateLidarPackage(path, key != nullptr ? key : "",
                                        extract != nullptr ? extract : "");
  } else {
    ret = lidar.StartUpdateLidar(path);
  }
  if (ret == UPDATE_IN_PROGRESS) {
    for (int i = 0; i < 600; ++i) {
      const int progress = lidar.GetUpdateProgress();
      const std::string status = lidar.GetUpdateStatus();
      if (progress >= 100 || status == "Completed" || status == "Update complete") {
        break;
      }
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
  const std::string status = lidar.GetUpdateStatus();
  std::cout << "[OTA] returned=" << ret << " status=" << status
            << " progress=" << lidar.GetUpdateProgress() << std::endl;
  return ret >= 0 || status == "Completed" || status == "Update complete";
}

} // namespace

void DemoReport::Add(const char *name, bool ok) {
  std::cout << "[" << name << "] " << (ok ? "true" : "false") << std::endl;
  items_[name] = ok;
}

int DemoReport::Finish() {
  bool all_ok = true;
  std::cout << "DEMO RESULT:" << std::endl;
  for (const auto &item : items_) {
    std::cout << item.first << " -> " << (item.second ? "true" : "false")
              << std::endl;
    all_ok = all_ok && item.second;
  }
  std::cout << "API checklist finished, continue outputting point clouds" << std::endl;
  return all_ok ? 0 : 1;
}

void DemoBeginChecklist(const char *name) {
  std::cout << "---------- API checklist: " << name << " ----------" << std::endl;
}

bool DemoSerialConfigWindow() {
  return g_serial_config_window;
}

bool DemoDifAfterSerialConfig() {
  return g_dif_after_serial_config;
}

bool DemoQueryDif(ILidarDevice &lidar, DemoReport *report, DemoState *state) {
  constexpr int kDifWaitMs = 30000;
  std::cout << "Query DIF frame status" << std::endl;
  const int dif_wait_ms = g_serial_config_window ? 500 : kDifWaitMs;
  state->dif_ready = WaitForDif(lidar, dif_wait_ms);
  report->Add("Query DIF frame status", state->dif_ready);
  if (state->dif_ready) {
    return true;
  }
  if (g_serial_config_window) {
    std::cout << "[Demo] DIF is not ready during the serial configuration window; continue control commands, then receive point clouds"
              << std::endl;
    return true;
  }
  std::cout << "[Demo] DIF is not ready, skip the remaining checklist and keep waiting for point clouds"
            << std::endl;
  return false;
}

void DemoQueryExternalVersion(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query external board version" << std::endl;
  const std::string version = lidar.QueryBoardVersion();
  std::cout << version << std::endl;
  report->Add("Query external board version", !version.empty());
}

void DemoQueryInternalVersion(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query internal board version" << std::endl;
  const std::string version = lidar.QueryInternalBoardVersion();
  std::cout << version << std::endl;
  report->Add("Query internal board version", !version.empty());
}

void DemoQuerySn(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query lidar SN" << std::endl;
  const std::string sn = lidar.QuerySNCode();
  std::cout << sn << std::endl;
  report->Add("Query lidar SN", !sn.empty());
}

void DemoQueryWorkMode(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query work mode" << std::endl;
  const std::string mode = lidar.QueryWorkMode();
  std::cout << mode << std::endl;
  report->Add("Query work mode", !mode.empty());
}

void DemoQueryTemperature(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query lidar temperature" << std::endl;
  const std::string temp = lidar.QueryTempValue();
  std::cout << temp << std::endl;
  report->Add("Query lidar temperature", !temp.empty());
}

void DemoQueryDiag(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query diagnostic raw values" << std::endl;
  lidar.QueryDiagValue();
  report->Add("Query diagnostic raw values", true);
}

void DemoQueryNetwork(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query network configuration" << std::endl;
  lidar.QueryNetInfo();
  report->Add("Query network configuration", true);
}

void DemoQueryProtocol(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query point cloud protocol type" << std::endl;
  const int protocol = lidar.QueryProtocolType();
  std::cout << protocol << std::endl;
  report->Add("Query point cloud protocol type", true);
}

void DemoQueryExtrinsic(ILidarDevice &lidar, DemoReport *report, DemoState *state) {
  std::cout << "Query lidar extrinsic parameters" << std::endl;
  state->extrinsic_ok = lidar.QueryLidarExtrinsic(state->extrinsic);
  std::cout << state->extrinsic.x << ", " << state->extrinsic.y << ", "
            << state->extrinsic.z << ", " << state->extrinsic.roll << ", "
            << state->extrinsic.pitch << ", " << state->extrinsic.yaw << std::endl;
  report->Add("Query lidar extrinsic parameters", state->extrinsic_ok);
}

void DemoQueryRing(ILidarDevice &lidar, DemoReport *report, DemoState *state) {
  std::cout << "Query ring type" << std::endl;
  state->ring_ok = lidar.QueryLidarRingType(state->ring_type);
  std::cout << state->ring_type << std::endl;
  report->Add("Query ring type", state->ring_ok);
}

void DemoQueryWorkParams(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query work-parameter table raw bytes" << std::endl;
  std::vector<uint8_t> raw;
  const bool ok = lidar.QueryLidarInfo(raw);
  std::cout << "bytes=" << raw.size() << std::endl;
  report->Add("Query work-parameter table raw bytes", ok);
}

void DemoSetExtrinsic(ILidarDevice &lidar, DemoReport *report, DemoState *state,
                      bool wait_dif) {
  constexpr int kDifWaitMs = 30000;
  std::cout << "Set lidar extrinsic parameters" << std::endl;
  bool ok = false;
  if (state->extrinsic_ok) {
    ok = lidar.SetLidarExtrinsic(state->extrinsic);
    if (ok && wait_dif) {
      WaitForDif(lidar, kDifWaitMs);
    }
  }
  report->Add("Set lidar extrinsic parameters", ok);
}

void DemoSetRing(ILidarDevice &lidar, DemoReport *report, DemoState *state,
                 bool wait_dif) {
  constexpr int kResetSettleMs = 11000;
  constexpr int kReadBackTimeoutMs = 3000;
  constexpr int kDifWaitMs = 30000;
  std::cout << "Set lidar ring type" << std::endl;
  bool ok = false;
  if (state->ring_ok && state->ring_type != 0xFFFF) {
    ok = lidar.SetLidarRingType(state->ring_type);
    if (ok && wait_dif) {
      std::this_thread::sleep_for(std::chrono::milliseconds(kResetSettleMs));
      uint16_t read_back = 0xFFFF;
      if (!lidar.QueryLidarRingType(read_back, kReadBackTimeoutMs)) {
        std::cout << "QueryLidarRingType failed after RESET" << std::endl;
        ok = false;
      } else if (read_back != state->ring_type) {
        std::cout << "ring type mismatch, expected " << state->ring_type
                  << " but got " << read_back << std::endl;
        ok = false;
      } else {
        WaitForDif(lidar, kDifWaitMs);
      }
    }
  }
  report->Add("Set lidar ring type", ok);
}

void DemoSetWorkMode(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Set lidar work mode" << std::endl;
  report->Add("Set lidar work mode", lidar.SetLidarMode(LidarMode::WORK_MODE));
}

void DemoSetNetwork(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Set network configuration" << std::endl;
  const DeviceInfoFrame &frame = lidar.GetDiagLastFrame();
  bool ok = false;
  if (!frame.local_addr.empty() && !frame.send_addr.empty()) {
    const NetworkConfig cfg(frame.local_addr, frame.local_gateway,
                            frame.local_subnet_mask, frame.send_addr,
                            frame.send_port_PCF, frame.send_port_DIF,
                            frame.send_port_IMU, frame.protocalType);
    ok = lidar.SetLidarNetworkConfig(cfg);
  }
  report->Add("Set network configuration", ok);
}

void DemoSetRegister(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Set lidar register" << std::endl;
  const RegisterParam reg{218, 2, 1};
  report->Add("Set lidar register", lidar.SetLidarRegister(reg));
}

void DemoRunOta(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "OTA update" << std::endl;
  report->Add("OTA update", RunDemoOta(lidar));
}

void DemoQueryHardwareVersion(ILidarDevice &lidar, DemoReport *report) {
  std::cout << "Query hardware version" << std::endl;
  uint32_t main_hw = 0;
  uint32_t data_hw = 0;
  lidar.QueryHardwareVersion(main_hw, data_hw);
  std::cout << "main=" << main_hw << " data=" << data_hw << std::endl;
  report->Add("Query hardware version", true);
}

int RunCommonDemo(ILidarDevice &lidar) {
  DemoReport report;
  DemoState state;
  DemoBeginChecklist("Common");
  if (DemoQueryDif(lidar, &report, &state)) {
    DemoQueryExternalVersion(lidar, &report);
  }
  return report.Finish();
}

int RunConfiguredDemo(ILidarDevice &lidar) {
  const std::unique_ptr<IDemo> demo = CreateDemo(lidar.GetLidarType());
  if (!demo) {
    std::cout << "This model prints point clouds only." << std::endl;
    return 0;
  }
  return demo->Run(lidar);
}

namespace {

using json = nlohmann::json;

const std::map<std::string, LidarType> kLidarTypeMap = {
  {"LT_Tensor16", tanway::LT_Tensor16},
  {"LT_Tensor32", tanway::LT_Tensor32},
  {"LT_Scope192", tanway::LT_Scope192},
  {"LT_Duetto", tanway::LT_Duetto},
  {"LT_TempoA1", tanway::LT_TempoA1},
  {"LT_TempoA2", tanway::LT_TempoA2},
  {"LT_ScopeMini", tanway::LT_ScopeMini},
  {"LT_TempoA3", tanway::LT_TempoA3},
  {"LT_TempoA4", tanway::LT_TempoA4},
  {"LT_Tensor48", tanway::LT_Tensor48},
  {"LT_Tensor48_Depth", tanway::LT_Tensor48_Depth},
  {"LT_Scope256", tanway::LT_Scope256},
  {"LT_Scope256_Depth", tanway::LT_Scope256_Depth},
  {"LT_FocusB1", tanway::LT_FocusB1},
  {"LT_Scope256_SmallBlind", tanway::LT_Scope256_SmallBlind},
  {"LT_FocusB2_B3_MP", tanway::LT_FocusB2_B3_MP},
  {"LT_Scope128H", tanway::LT_Scope128H},
  {"LT_Scope128", tanway::LT_Scope128},
  {"LT_Scope128F", tanway::LT_Scope128F},
  {"LT_FocusB2_64", tanway::LT_FocusB2_64},
  {"LT_FocusT", tanway::LT_FocusT},
  {"LT_TW360", tanway::LT_TW360},
  {"LT_TW360_96", tanway::LT_TW360_96},
  {"LT_Scope128S", tanway::LT_Scope128S},
  {"LT_C2503", tanway::LT_C2503},
  {"LT_Scope_G", tanway::LT_Scope_G},
  {"LT_ScopeX", tanway::LT_ScopeX},
  {"LT_TW360S_16_serialPort_A2", tanway::LT_TW360S_16_serialPort_A2},
  {"LT_TW360S_24_serialPort_B", tanway::LT_TW360S_24_serialPort_B},
  {"LT_TW360S_24_ETH", LT_TW360S_24_ETH}};

bool FillConnection(const json &node, DemoConfig *cfg, bool offline) {
  if (!node.is_object()) {
    return false;
  }
  if (offline) {
    cfg->pcap_path = node.value("pcap_file_path", cfg->pcap_path);
    cfg->need_replay = node.value("need_replay", cfg->need_replay);
  } else {
    cfg->host_ip = node.value("host_ip", cfg->host_ip);
  }
  cfg->lidar_ip = node.value("lidar_ip", cfg->lidar_ip);
  cfg->data_port = node.value("data_port", cfg->data_port);
  cfg->dif_port = node.value("dif_port", cfg->dif_port);
  cfg->imu_port = node.value("imu_port", cfg->imu_port);
  cfg->lidar_id = node.value("lidar_id", cfg->lidar_id);
  return true;
}

} // namespace

bool LoadDemoConfig(const std::string &path, DemoConfig *cfg) {
  if (cfg == nullptr) {
    return false;
  }
  std::ifstream in(path);
  if (!in) {
    std::cerr << "Unable to open configuration file: " << path << std::endl;
    return false;
  }
  json config;
  try {
    in >> config;
  } catch (const std::exception &e) {
    std::cerr << "Error parsing configuration file: " << e.what() << std::endl;
    return false;
  }
  cfg->lidar_mode = config.value("lidar_mode", cfg->lidar_mode);
  if (config.contains("lidar_type")) {
    const std::string type_name = config["lidar_type"];
    const auto it = kLidarTypeMap.find(type_name);
    if (it != kLidarTypeMap.end()) {
      cfg->lidar_type = it->second;
      cfg->lidar_type_name = type_name;
    } else {
      std::cout << "Warning: Unknown lidar type \"" << type_name
                << "\", using default type Duetto" << std::endl;
    }
  }
  const bool offline = cfg->lidar_mode == "off-line";
  const char *section = offline ? "off-line_config" : "on-line_config";
  if (!config.contains(section) || !FillConnection(config[section], cfg, offline)) {
    std::cerr << section << " is missing or invalid" << std::endl;
    return false;
  }
  if (config.contains("serial_config") && config["serial_config"].is_object()) {
    const json &serial = config["serial_config"];
    cfg->serial_data_port = serial.value("data_port", cfg->serial_data_port);
    cfg->serial_data_baud = serial.value("data_baudrate", cfg->serial_data_baud);
    cfg->serial_control_port = serial.value("control_port", cfg->serial_control_port);
    cfg->serial_control_baud = serial.value("control_baudrate", cfg->serial_control_baud);
    cfg->serial_dual_port = serial.value("serial_dual_port", cfg->serial_dual_port);
    cfg->pcf_dual_port = serial.value("pcf_dual_port", cfg->pcf_dual_port);
    if (!cfg->serial_dual_port) {
      cfg->pcf_dual_port = false;
    }
  }
  if (config.contains("ota_config") && config["ota_config"].is_object()) {
    const json &ota = config["ota_config"];
    cfg->ota_enabled = ota.value("enabled", cfg->ota_enabled);
    cfg->firmware_path = ota.value("firmware_path", cfg->firmware_path);
  }
  if (config.contains("algo_config") && config["algo_config"].is_object()) {
    const json &algo = config["algo_config"];
    cfg->algo_enabled = algo.value("enabled", cfg->algo_enabled);
    cfg->algo_table_path = algo.value("algo_table_path", cfg->algo_table_path);
  }
  return true;
}

const char *DemoChecklistTitle(LidarType type) {
  switch (type) {
  case LT_TW360S_24_serialPort_B:
    return "S24 serial";
  case LT_TW360S_24_ETH:
    return "S24 Ethernet";
  case LT_TW360S_16_serialPort_A2:
    return "S360";
  case LT_TW360:
    return "TW360";
  case LT_Scope128:
  case LT_Scope128S:
    return "Scope128/S";
  case LT_ScopeX:
    return "ScopeX2";
  default:
    return "point clouds only";
  }
}

void PrintDemoPlan(const std::string &path, const DemoConfig &cfg) {
  std::cout << "========== Tanway LiDAR demo ==========" << std::endl;
  std::cout << "config:    " << path << std::endl;
  std::cout << "mode:      " << cfg.lidar_mode << std::endl;
  std::cout << "model:     " << cfg.lidar_type_name << std::endl;
  std::cout << "checklist: " << DemoChecklistTitle(cfg.lidar_type) << std::endl;
  if (cfg.lidar_mode == "off-line") {
    std::cout << "replay:    " << cfg.pcap_path
              << (cfg.need_replay ? " (loop)" : "") << std::endl;
  } else {
    std::cout << "link:      lidar " << cfg.lidar_ip << ", host " << cfg.host_ip
              << ", data " << cfg.data_port << ", dif " << cfg.dif_port
              << ", imu " << cfg.imu_port << std::endl;
  }
  if (IsSerialLidarType(cfg.lidar_type)) {
    if (!cfg.serial_dual_port) {
      std::cout << "serial:    " << cfg.serial_data_port
                << " carries both configuration and point clouds. "
                << "Configure for 8s after power-on, then receive point clouds."
                << std::endl;
    } else if (cfg.pcf_dual_port) {
      std::cout << "serial:    configure on " << cfg.serial_control_port
                << " for 8s, then point clouds arrive on "
                << cfg.serial_data_port << " and " << cfg.serial_control_port
                << "." << std::endl;
    } else {
      std::cout << "serial:    point clouds on " << cfg.serial_data_port
                << ", configuration on " << cfg.serial_control_port << "."
                << std::endl;
    }
  }
  std::cout << "ota:       " << (cfg.ota_enabled ? cfg.firmware_path : "disabled")
            << std::endl;
  std::cout << "algo:      " << (cfg.algo_enabled ? cfg.algo_table_path : "disabled")
            << std::endl;
  std::cout << "Next: run the API checklist, then keep printing point clouds."
            << std::endl;
}

// 单物理口，或双物理口且点云两路发送时，上电后先占用配置通道 8 秒。
bool UsesSerialConfigWindow(const DemoConfig &cfg) {
  return IsSerialLidarType(cfg.lidar_type) && cfg.lidar_mode == "on-line" &&
         (!cfg.serial_dual_port || cfg.pcf_dual_port);
}

bool StartDemoFromConfig(const DemoConfig &cfg, ILidarObserver *observer,
                         std::unique_ptr<ILidarDevice> *device,
                         std::unique_ptr<ILidarAlgo> *algo) {
  if (observer == nullptr || device == nullptr || algo == nullptr) {
    return false;
  }
  g_demo_ota.from_config = true;
  g_demo_ota.enabled = cfg.ota_enabled;
  g_demo_ota.firmware_path = cfg.firmware_path;

  if (cfg.lidar_mode == "on-line") {
    *device = ILidarDevice::Create(
      cfg.lidar_ip, cfg.host_ip, cfg.data_port, cfg.dif_port, observer,
      cfg.lidar_type, false, cfg.lidar_id, cfg.imu_port);
  } else if (cfg.lidar_mode == "off-line") {
    *device = ILidarDevice::Create(
      cfg.pcap_path, cfg.lidar_ip, cfg.data_port, cfg.dif_port, observer,
      cfg.lidar_type, cfg.need_replay, cfg.lidar_id, cfg.imu_port);
  } else {
    std::cerr << "Unknown lidar mode: " << cfg.lidar_mode << std::endl;
    return false;
  }
  if (!*device) {
    std::cerr << "ILidarDevice::Create failed" << std::endl;
    return false;
  }

  if (IsSerialLidarType(cfg.lidar_type)) {
    (*device)->SetSerialDualPortFlag(false);
    if (!cfg.serial_dual_port) {
      (*device)->SetSerialControlPort(cfg.serial_data_port, cfg.serial_data_baud);
      if (!(*device)->SetSerialDataPort(cfg.serial_data_port, cfg.serial_data_baud)) {
        std::cerr << "[serial] SetSerialDataPort failed: " << cfg.serial_data_port
                  << std::endl;
        return false;
      }
      std::cout << "[serial] single port: " << cfg.serial_data_port
                << " baud=" << cfg.serial_data_baud
                << " is shared by configuration and point cloud" << std::endl;
    } else {
      (*device)->SetSerialControlPort(cfg.serial_control_port, cfg.serial_control_baud);
      if (!(*device)->SetSerialDataPort(cfg.serial_data_port, cfg.serial_data_baud)) {
        std::cerr << "[serial] SetSerialDataPort failed: " << cfg.serial_data_port
                  << std::endl;
        return false;
      }
      if (cfg.pcf_dual_port) {
        std::cout << "[serial] pcf_dual_port: configuration on " << cfg.serial_control_port
                  << ", then point cloud on " << cfg.serial_data_port
                  << " and " << cfg.serial_control_port << std::endl;
      } else {
        std::cout << "[serial] point cloud on " << cfg.serial_data_port
                  << " baud=" << cfg.serial_data_baud
                  << ", configuration on " << cfg.serial_control_port
                  << " baud=" << cfg.serial_control_baud << std::endl;
      }
    }
  }

  if (cfg.algo_enabled) {
    *algo = ILidarAlgo::Create(cfg.lidar_type, cfg.algo_table_path);
    if (*algo) {
      (*device)->SetLidarAlgo(algo->get());
      std::cout << "Algorithm configuration loaded: " << cfg.algo_table_path
                << std::endl;
    } else {
      std::cerr << "ILidarAlgo::Create failed: " << cfg.algo_table_path << std::endl;
    }
  }

  std::cout << "SDK Version:" << (*device)->VersionNumber() << std::endl;
  if (UsesSerialConfigWindow(cfg)) {
    return true;
  }
  if (!(*device)->Start(true)) {
    std::cerr << "Lidar Start failed" << std::endl;
    return false;
  }
  return true;
}

int RunConfigDemoMain(int argc, char **argv, int (*run_demo)(ILidarDevice &)) {
  std::string config_path = "../config/lidar_config.json";
  if (argc > 1) {
    config_path = argv[1];
  }
  DemoConfig cfg;
  if (!LoadDemoConfig(config_path, &cfg)) {
    return 1;
  }
  PrintDemoPlan(config_path, cfg);
  InitSpdlogAsync("info", "tw_log.log", 1024 * 1024 * 10, 5);
  SPDLOG_INFO("spdlog init ...");

  std::unique_ptr<ILidarDevice> device;
  std::unique_ptr<ILidarAlgo> algo;
  if (!StartDemoFromConfig(cfg, &DemoObserver(), &device, &algo)) {
    return 1;
  }
  if (UsesSerialConfigWindow(cfg)) {
    constexpr auto kConfigWindow = std::chrono::seconds(8);
    std::cout << "[serial] configuration window is 8s after power-on, then the serial port is reallocated for point cloud"
              << std::endl;
    g_serial_config_window = true;
    const auto window_begin = std::chrono::steady_clock::now();
    if (run_demo != nullptr) {
      run_demo(*device);
    }
    g_serial_config_window = false;
    const auto elapsed = std::chrono::steady_clock::now() - window_begin;
    if (elapsed < kConfigWindow) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(kConfigWindow - elapsed);
      std::cout << "[serial] " << left.count()
                << " ms left in the configuration window" << std::endl;
      std::this_thread::sleep_for(left);
    }
    if (cfg.pcf_dual_port) {
      device->SetSerialDualPortFlag(true);
      device->SetSerialMixedPortConfig(
        cfg.serial_data_port, cfg.serial_control_port,
        cfg.serial_data_baud, cfg.serial_control_baud);
      std::cout << "[serial] reallocating ports for dual point cloud, data="
                << cfg.serial_data_port
                << " control=" << cfg.serial_control_port << std::endl;
    } else {
      std::cout << "[serial] reallocating " << cfg.serial_data_port
                << " from configuration to point cloud" << std::endl;
    }
    if (!device->Start(true)) {
      std::cerr << "Lidar Start failed" << std::endl;
      return 1;
    }
    if (cfg.lidar_type == LT_TW360S_24_serialPort_B && run_demo != nullptr) {
      g_dif_after_serial_config = true;
      run_demo(*device);
      g_dif_after_serial_config = false;
    }
  } else if (run_demo != nullptr) {
    run_demo(*device);
  }
  std::cout << "========== Point clouds (Ctrl+C to exit) ==========" << std::endl;
  while (true) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  return 0;
}

} // namespace tanway

#ifdef DEMO_COMMON_MAIN

int main(int argc, char *argv[]) {
  return tanway::RunConfigDemoMain(argc, argv, tanway::RunConfiguredDemo);
}

#endif
