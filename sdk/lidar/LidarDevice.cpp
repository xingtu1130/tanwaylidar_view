#define _GNU_SOURCE

#define _TERMIOS_H // 阻止标准 termios.h 被包含

#include "LidarDevice.h"
#include "communicator/transport/SerialTransport.h"
#include "communicator/control/S360Communicator.h"
#include "communicator/transport/UdpControlTransport.h"
#include <array>
#include <fstream>
#include <functional>
#include <iostream>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <sstream>
#include <utility>
#include <vector>
#include "json.hpp"
#include "SerialRingTypeConfig.h"
#ifndef _WIN32
#include <sys/stat.h>
#endif

#ifdef __linux__
#include "spdlog/spdlog.h"
#include <asm/termbits.h> // 提供 struct termios2, BOTHER, TCGETS2, TCSETS2
#include <fcntl.h>
#include <sys/ioctl.h> // ioctl, TCFLSH, TCIOFLUSH
#include <unistd.h>
#endif

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "Ws2_32.lib")
#endif
namespace tanway {
constexpr int MAX_UDP_COUNT = 50000; // 时间分帧模式最大一帧内的udp包数
// constexpr int MAX_UDP_COUNT_IN_FRAME = 2000; // 每帧最大udp包数
constexpr int MIN_UDP_COUNT_IN_FRAME = 400; // 每帧最小udp包数

constexpr float gyro_scale_table[8] = {
  1.0f / 16.4f, 1.0f / 32.8f, 1.0f / 65.5f, 1.0f / 131.0f,
  1.0f / 262.0f, 1.0f / 524.3f, 1.0f / 1048.6f, 1.0f / 2097.2f};

constexpr float accel_scale_table[4] = {1.0f / 2048.0f, 1.0f / 4096.0f,
                                        1.0f / 8192.0f, 1.0f / 16384.0f};

// S360 IMU ICM42607 角速度系数表
constexpr float gyro_scale_table_icm42607[8] = {
  1.0f / 16.4f, 1.0f / 32.8f, 1.0f / 65.5f, 1.0f / 131.0f,
  1.0f / 262.0f, 1.0f / 524.3f, 1.0f / 1048.6f, 1.0f / 2097.2f};

// S360 IMU SCS3301 or IMU LSM6DSO 角速度系数表
constexpr float gyro_scale_table_scs3301[4] = {
  1.0f / 14.29f, 1.0f / 28.57f, 1.0f / 57.14f, 1.0f / 114.29f};

std::unique_ptr<ILidarDevice>
ILidarDevice::Create(const std::string &lidar, const std::string &localIP,
                     int localPointloudPort, int localDIFPort,
                     ILidarObserver *lidarObserver, LidarType lidarType,
                     bool repeat, int lidarID, int localIMUPort) {
  return std::unique_ptr<ILidarDevice>(
    new LidarDevice(lidar, localIP, localPointloudPort, localDIFPort,
                    lidarObserver, lidarType, repeat, lidarID, localIMUPort));
}

LidarDevice::~LidarDevice() {
  Stop();
  StopUdpRecording(); // 停止文件录制
  StopFrameCsvLog();
}

std::string ILidarDevice::VersionNumber() {
  return versionNumber;
}
std::string ILidarDevice::DebugString() {
  return debugString;
}

void ILidarDevice::InitLog(const std::string &log_level,
                           const std::string &log_file, int log_size,
                           int log_number) {
#ifdef __linux__
  InitSpdlogAsync(log_level, log_file, log_size, log_number);
#else
  (void)log_level;
  (void)log_file;
  (void)log_size;
  (void)log_number;
#endif
}

void ILidarDevice::WriteLog(const std::string &message,
                            const std::string &log_level) {
  UnifiedLog(log_level, message);
}

namespace {
constexpr int kQueryTimeoutMs = 3000;
std::mutex g_config_dir_mu;
std::string g_config_dir;
std::atomic<uint32_t> g_test_log{0};

bool TestLogOn(uint32_t bit) {
  return (g_test_log.load(std::memory_order_relaxed) & bit) != 0;
}

std::string JoinConfigPath(const std::string &dir, const std::string &file) {
  if (dir.empty()) {
    return file;
  }
  const char last = dir.back();
  if (last == '/' || last == '\\') {
    return dir + file;
  }
  return dir + "/" + file;
}

bool IsExistingDirectory(const std::string &path) {
#ifdef _WIN32
  const DWORD attrs = GetFileAttributesA(path.c_str());
  return attrs != INVALID_FILE_ATTRIBUTES && (attrs & FILE_ATTRIBUTE_DIRECTORY);
#else
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
#endif
}
} // namespace

bool ILidarDevice::SetConfigDirectory(const std::string &dir) {
  if (dir.empty() || !IsExistingDirectory(dir)) {
    UnifiedLog("TW_ERR",
               "SetConfigDirectory: directory does not exist: " + dir);
    return false;
  }
  const std::string json_path = JoinConfigPath(dir, "algo_table.json");
  std::ifstream in(json_path);
  if (!in) {
    UnifiedLog("TW_ERR",
               "SetConfigDirectory: missing algo_table.json in " + dir);
    return false;
  }
  try {
    nlohmann::json table;
    in >> table;
    if (!table.is_object()) {
      UnifiedLog("TW_ERR",
                 "SetConfigDirectory: algo_table.json is not a JSON object");
      return false;
    }
  } catch (const std::exception &e) {
    UnifiedLog("TW_ERR",
               std::string("SetConfigDirectory: invalid algo_table.json: ") + e.what());
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(g_config_dir_mu);
    g_config_dir = dir;
  }
  UnifiedLog("TW_INFO", "SetConfigDirectory: " + dir);
  return true;
}

std::string ILidarDevice::GetConfigDirectory() {
  std::lock_guard<std::mutex> lock(g_config_dir_mu);
  return g_config_dir;
}

void ILidarDevice::SetTestLog(uint32_t logs) {
  g_test_log.store(logs, std::memory_order_relaxed);
}

uint32_t ILidarDevice::GetTestLog() {
  return g_test_log.load(std::memory_order_relaxed);
}

bool LidarDevice::Start(bool play) {
  std::lock_guard<std::mutex> lock(_mutex);
  if (!_lidarObserver) {
    std::cout << "[lidar]: Lidar Observer can not be null!" << std::endl;
    return false;
  }

  if (_status != LD_STOPED) {
    std::cout << "[lidar]: Lidar wrong status!" << std::endl;
    return false;
  }

#ifdef _WIN32
  WSADATA wsd;
  int nResult = WSAStartup(MAKEWORD(2, 2), &wsd);
  if (nResult != NO_ERROR) {
    std::cout << "[lidar]: WSAStartup failed!" << std::endl;
    return false;
  }
#endif

  _pointCloudPtr = make_shared_point_cloud;
  _pointCloudPtr->header.frame_id = _frameID;
  _pointCloudPtr->reserve(10000);
  // _pointCloudBackUpPtr = make_shared_point_cloud;
  // make_shared_point_cloud->reserve(10000);

  ResetFrameBoundaryState();

  _run.store(true);
  _callbackdone.store(true);
  _play.store(play);
  _parsing.store(false);
  _seeking.store(false);
  bool isSerialType = IsSerialLidarType(_lidarType);

  bool isLiveStream = isValidIp(
    _lidarIPOrPcapPath); // true 代表实时流(IP)，false 代表本地回放(PCAP/BIN)

  if (isSerialType && isLiveStream) {
    ReleaseSerialControlChannel();
    if (_serialPortPath.empty() || _serialBaudRate <= 0) {
      std::cout << "[lidar]: data port and baud required before Start "
                   "(SetSerialDataPort / SetSerialMixedPortConfig)!"
                << std::endl;
      _run.store(false);
      return false;
    }
    if (_serialDualPort) {
      if (_serialControlPort.empty() || _serialControlBaudRate <= 0) {
        std::cout << "[lidar]: dual-port mode requires control port and baud "
                     "before Start!"
                  << std::endl;
        _run.store(false);
        return false;
      }
      _serialOutputProtocol = SerialOutputProtocol::Mixed;
    } else {
      _serialOutputProtocol = SerialOutputProtocol::Platform;
    }
    _serialConnectPhase = SERIAL_CONNECT_RUNNING;
  }

  if (!isLiveStream) {
    // ----------------- 场景 1：本地文件回放 -----------------
    // 无论是网口还是串口雷达，解析本地文件的方式完全一致
    _workThread = std::thread(&LidarDevice::ReadFromLocalThread, this);
    _decodeThread = std::thread(&LidarDevice::DecodeThread, this);

  } else {
    // ----------------- 场景 2：实时数据接收 -----------------
    if (isSerialType) {
      if (_serialDualPort) {
        if (!SetupSerialReceivePipeline()) {
          _run.store(false);
          UnifiedLog("TW_ERR", "Start: SetupSerialReceivePipeline failed");
          return false;
        }
        _workThread =
          std::thread(&LidarDevice::ReadFromSerialDataPortThread, this);
        _serialControlThread =
          std::thread(&LidarDevice::ReadFromSerialControlThread, this);
        _decodeThread = std::thread(&LidarDevice::DecodeThread, this);
        _decodeAuxThread = std::thread(&LidarDevice::DecodeAuxThread, this);
      } else {
        // 单路串口：点云与 IMU/DIF 分队列，避免点云解算阻塞 IMU/DIF
        _workThread = std::thread(&LidarDevice::ReadFromSerialThread, this);
        _decodeThread = std::thread(&LidarDevice::DecodeThread, this);
        _decodeAuxThread = std::thread(&LidarDevice::DecodeAuxThread, this);
      }
    } else {
      // 2.2 网口(UDP)实时接收
      _workThread = std::thread(&LidarDevice::ReadFromNetworkThread, this);
      _decodeThread = std::thread(&LidarDevice::DecodeThread, this);
    }
  }

  _status = LD_STARTED;
  return true;
}

void LidarDevice::SetPlayRate(float rate) {
  if (rate >= 0.5 && rate <= 4.0)
    _rate = rate;
}

void LidarDevice::Stop() {
  _parsing.store(false);
  _run.store(false);
  _play.store(false);

  if (_workThread.joinable())
    _workThread.join();
  if (_serialControlThread.joinable())
    _serialControlThread.join();
  if (_serialMixedPipelineReady) {
    _mixedFrameBuffer.AbortReadyWait();
  }
  if (_decodeThread.joinable())
    _decodeThread.join();
  if (_decodeAuxThread.joinable())
    _decodeAuxThread.join();
  if (_parsePcapThread.joinable())
    _parsePcapThread.join();

  StopFrameCsvLog();

  // 释放点云容器、解码包池资源
  _packageList.Clear();
  _auxPackageList.Clear();
  if (_pointCloudPtr) {
    _pointCloudPtr->clear();
  }
  _isFirstPoint = true;

  if (_serialReceivePipelineReady || _serialMixedPipelineReady) {
    TeardownSerialReceivePipeline();
  } else {
    CloseSerialPort();
  }
#ifndef _WIN32
  _tw360Communicator.reset();
#endif
#ifdef _WIN32
  WSACleanup();
#endif

  // 清空串口线束类型状态
  std::lock_guard<std::mutex> lock(_mutex);
  if (UsesS360DeviceProfile(_lidarType)) {
    ResetSerialRingState();
  }
  // 清空分帧相关状态
  ResetFrameBoundaryState();

  // 清空雷达就绪标志位
  _isLidarReady = false;
  _scopeDeviceType = -1;
  m_TW360Status = 0;
  _status = LD_STOPED;

  // 清空其他状态位
  _nowDIFstamp = 0;
  _lastDIFstamp = 0;
  _DIFstamp_sec = 0;
  _receivedDIFstamp = 0;
}

void LidarDevice::SetDistanceRange(double min, double max) {
  if (min < max) {
    _dis_min = min;
    _dis_max = max;
  }
}

void LidarDevice::SetAngleRange(double min, double max) {
  if (min < max) {
    m_startAngle = min;
    m_endAngle = max;
  }
}
void LidarDevice::SetRosSDKVersion(std::string rosSDKVersion) {
  //_diag_lastFrame.rosSDKVersion = rosSDKVerSerial;
}

bool LidarDevice::StartParsePcap() {
  std::lock_guard<std::mutex> lock(_mutex);

  if (_lidarObserver == nullptr) {
    std::cout << "[lidar]: _lidarObserver is nullptr" << std::endl;
    return false;
  }

  if (_parsing || _status != LD_STOPED) {
    ReportException(Exception(ERR_PCAP_FILE_INVALID, "[lidar]: Lidar wrong status!"));
    return false;
  }

  if (isValidIp(_lidarIPOrPcapPath)) {
    ReportException(Exception(ERR_PCAP_FILE_INVALID,
                              "[lidar]: online mode , can not parse pcap!"));
    return false;
  }

  std::ifstream inStream(_lidarIPOrPcapPath,
                         std::ios_base::in | std::ios_base::binary);
  if (!inStream) {
    ReportException(Exception(ERR_OPEN_PCAP_FAILED, "[lidar]: Open pcap file failed!"));
    return false;
  }

  inStream.seekg(sizeof(Pcap_FileHeader), std::ios::beg);
  if (inStream.eof()) {
    ReportException(Exception(ERR_PCAP_FILE_INVALID, "[lidar]: The pcap file is invalid!"));
    return false;
  } else {
    ReportException(Exception(TIPS_OPEN_PCAP_SUCCESS,
                              std::string("[lidar]: ParsePcap Open pcap file ") + _lidarIPOrPcapPath + " successed!"));
  }

  inStream.close();
  _parsing.store(true);
  _parsePcapThread =
    std::thread(std::bind(&LidarDevice::ParsePcapThread, this));
  _status = LD_PARSING;
  return true;
}

void LidarDevice::StopParsePcap() {
  _parsing.store(false);
  if (_parsePcapThread.joinable())
    _parsePcapThread.join();
}

void LidarDevice::SeekFrame(int index) {
  if (index > 0 && index < _seekPointCloud.size() && _parsed)
    _frameIndex.store(index);
}

void LidarDevice::UpdateFrame() {
  _frameIndex.store(_curIndex);
}

bool LidarDevice::GetPlayMode() {
  return isValidIp(_lidarIPOrPcapPath);
}

void LidarDevice::SetEchoNum(EchoNum echoNum) {
  _echoNum = echoNum;
}

void LidarDevice::SetFrameID(const std::string &frameID) {
  _frameID = frameID;
  if (_pointCloudPtr)
    _pointCloudPtr->header.frame_id = _frameID;
}

void LidarDevice::SetMirrorVerAngleOffset(float a, float b, float c) {
  m_MirrorVerAngleOffset[0] = a;
  m_MirrorVerAngleOffset[1] = b;
  m_MirrorVerAngleOffset[2] = c;
}

void LidarDevice::SetMirrorHorAngleOffset(float a, float b, float c) {
  m_MirrorHorAngleOffset[0] = a;
  m_MirrorHorAngleOffset[1] = b;
  m_MirrorHorAngleOffset[2] = c;
}

void LidarDevice::SetCoreVerAngleOffset(float l, float r) {
  m_LeftRightMechCoreVerAngleOffset[0] = l;
  m_LeftRightMechCoreVerAngleOffset[1] = r;
}

void LidarDevice::SetCoreHorAngleOffset(float l, float r) {
  m_LeftRightMechCoreHorAngleOffset[0] = l;
  m_LeftRightMechCoreHorAngleOffset[1] = r;
}

void LidarDevice::SetXYZRotateAngle(float x, float y, float z) {
  m_transformRotateX = x;
  m_transformRotateY = y;
  m_transformRotateZ = z;
  if (abs(m_transformRotateX) > 0.0 || abs(m_transformRotateY) > 0.0 || abs(m_transformRotateZ) > 0.0)
    m_rotate_enabled = true;

  // 计算各轴三角函数值
  const float sx = sin(x * m_calRA), cx = cos(x * m_calRA);
  const float sy = sin(y * m_calRA), cy = cos(y * m_calRA);
  const float sz = sin(z * m_calRA), cz = cos(z * m_calRA);

  // z（yaw）-y(pitch)-x(roll)顺序旋转
  m_rotationMatrix[0][0] = cz * cy;
  m_rotationMatrix[0][1] = cz * sy * sx - sz * cx;
  m_rotationMatrix[0][2] = cz * sy * cx + sz * sx;

  m_rotationMatrix[1][0] = sz * cy;
  m_rotationMatrix[1][1] = sz * sy * sx + cz * cx;
  m_rotationMatrix[1][2] = sz * sy * cx - cz * sx;

  m_rotationMatrix[2][0] = -sy;
  m_rotationMatrix[2][1] = cy * sx;
  m_rotationMatrix[2][2] = cy * cx;
}

void LidarDevice::SetXYZTransVec(float x, float y, float z) {
  m_transformMoveX = x;
  m_transformMoveY = y;
  m_transformMoveZ = z;
  if (abs(m_transformMoveX) > 0.0 || abs(m_transformMoveY) > 0.0 || abs(m_transformMoveZ) > 0.0)
    m_move_enabled = true;
}

void LidarDevice::SetXForwardFlag() {
  m_x_forward_flag = true;
}

int LidarDevice::GetPcapFrameNum() {
  return _seekPointCloud.size() - 1;
}

void LidarDevice::SetLidarAlgo(ILidarAlgo *lidarAlgo) {
  _lidarAlgo = lidarAlgo;
}
// 设置雷达的时间戳类型
void LidarDevice::SetTimeStampType(const std::string &timestamp) {
  _stampType = timestamp;
}
// 设置使用雷达时间还是系统时间
void LidarDevice::SetLidarTime(bool lidartime) {
  _is_lidar_time = lidartime;
}

// 设置使用时间戳单位为秒还是微秒
void LidarDevice::SetPointTimeSec(bool usePointTimeSec) {
  _is_usePointTimeSec = usePointTimeSec;
}

void LidarDevice::SetGToMs2(bool calGToMs2) {
  _calGToMs2 = calGToMs2;
}

void LidarDevice::SetTimeWindowMode(bool useTimeWindow) {
  _use_time_windows = useTimeWindow;
}

void LidarDevice::SetFrameSplit(bool frameSplit) {
  _cycle_count_frame_split = frameSplit;
}

void LidarDevice::SetTW360SubFrameSplit(bool enable) {
  if (enable && _lidarType != LT_TW360) {
    UnifiedLog("TW_WARN",
               "SetTW360SubFrameSplit ignored: lidar type is not TW360");
    _tw360_subframe_split = false;
    _tw360_split_progress = 0;
    return;
  }
  _tw360_subframe_split = enable;
  _tw360_split_progress = 0;
}

// 帧号变化，或包号在 450 以内跨过新的 50 倍数，当前包作为段尾。
bool LidarDevice::TW360SubFrameSplit(const char *udpData) {
  constexpr int kTW360SubFrameStep = 50;
  constexpr int kTW360SubFrameMaxPkg = 450;
  constexpr int kTW360SubFrameMaxProgress =
      kTW360SubFrameMaxPkg / kTW360SubFrameStep;

  const int pkg = TwoHextoInt(udpData[6], udpData[7]);
  const int frame = TwoHextoInt(udpData[4], udpData[5]);
  _packets_per_frame_in_theory = TwoHextoInt(udpData[21], udpData[22]);
  _period_count_now_frame = _period_count;

  bool split = false;
  // 分帧条件1：帧号跳变
  if (_period_count >= 0 && frame != _period_count) {
    split = true;
    _tw360_split_progress = pkg > kTW360SubFrameMaxPkg
                                ? kTW360SubFrameMaxProgress
                                : pkg / kTW360SubFrameStep;
  }
  // 分帧条件2：包号不超过 450，同一个帧，包号跨过了新的 50 的倍数
  else if (pkg > 0 && pkg <= kTW360SubFrameMaxPkg &&
           pkg / kTW360SubFrameStep > _tw360_split_progress) {
    _tw360_split_progress = pkg / kTW360SubFrameStep;
    split = true;
  }

  _cur_udp_count = pkg;
  _period_count = frame;
  return split;
}

void LidarDevice::FinishTW360Packet(TWPointCloud::Points &points, bool frameSplit,
                                    uint64_t frameIndex, int periodBefore) {
  if (_tw360_subframe_split && periodBefore >= 0 &&
      _period_count != periodBefore) {
    // 跨周期时当前包属于新周期，先发布上一小帧。
    if (_pointCloudPtr && _pointCloudPtr->size() > 0) {
      PointCloudCallback(true, frameIndex);
      _udp_count = 0;
      _isFirstPoint = true;
    }
    PointCloudCallback(points, false, frameIndex);
    _callbackdone.store(true);
    return;
  }
  PointCloudCallback(points, frameSplit, frameIndex);
}

void LidarDevice::SetUdpROSmsg(bool udpROSmsg) {
  _is_useUdpROSmsg = udpROSmsg;
}

void LidarDevice::SetVerticalSampleInterval(int verticalSampleInterval) {
  _is_verticalSampleInterval = verticalSampleInterval;
}

void LidarDevice::SetLogLevel(const std::string &log_level) {
  std::string lvlNorm = log_level;
  std::transform(
    lvlNorm.begin(), lvlNorm.end(), lvlNorm.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
#ifdef __linux__
  if (lvlNorm == "trace")
    spdlog::set_level(spdlog::level::trace);
  else if (lvlNorm == "debug")
    spdlog::set_level(spdlog::level::debug);
  else if (lvlNorm == "info")
    spdlog::set_level(spdlog::level::info);
  else if (lvlNorm == "warn")
    spdlog::set_level(spdlog::level::warn);
  else if (lvlNorm == "err")
    spdlog::set_level(spdlog::level::err);
  else if (lvlNorm == "critical")
    spdlog::set_level(spdlog::level::critical);
  else if (lvlNorm == "off")
    spdlog::set_level(spdlog::level::off);
  else
    spdlog::set_level(spdlog::level::info);
  SPDLOG_INFO("Log level set to '{}'", lvlNorm);
#endif
}

int LidarDevice::QueryDataPortPendingTtyRxBytes() {
#ifdef __linux__
  if (!IsSerialLidarType(_lidarType)) {
    return -1;
  }
  // 双口使用独立数据口；单口查询串口接收队列。
  if (_serialDualPort) {
    return _dataPortIo.QueryDataPortPendingTtyRxBytes();
  }
  if (_serialFd < 0) {
    return -1;
  }
  int pending = 0;
  if (ioctl(_serialFd, FIONREAD, &pending) != 0) {
    return -1;
  }
  return pending;
#else
  // 此功能仅用于 Linux，其他平台返回不可用。
  return -1;
#endif
}

bool LidarDevice::SetSerialDataPort(const std::string &port, int baudRate) {
  if (port.empty() || baudRate <= 0) {
    return false;
  }
  _serialPortPath = port;
  _serialBaudRate = baudRate;
  return true;
}

void LidarDevice::BeginSerialReconfig() {
  _isLidarReady = false;
  m_TW360Status = 0;
  _packets_per_frame_in_theory = 0;
  _nowDIF_count = 0;
  _lastDIF_count = 0;
  _nowDIFstamp = 0;
  _lastDIFstamp = 0;
  _DIFstamp_sec = 0;
  _receivedDIFstamp = 0;
  ResetSerialRingState();
  ResetFrameBoundaryState();
  _packageList.Clear();
  _auxPackageList.Clear();
  if (_pointCloudPtr) {
    _pointCloudPtr->clear();
  }
  _isFirstPoint = true;
  _lidarReadyTimes = 0;
}

void LidarDevice::ReportSerialReconfigTip(const std::string &msg) {
  ReportException(Exception(TIPS_NOMATCH_DEVICE, msg));
  UnifiedLog("TW_WARN", msg);
}

void LidarDevice::ReleaseSerialControlChannel() {
  if (_s360Communicator) {
    _s360Communicator->Close();
    _s360Communicator.reset();
  }
}

void LidarDevice::SetSerialControlPort(const std::string &port, int baudRate) {
  if (!port.empty())
    _serialControlPort = port;
  if (baudRate > 0)
    _serialControlBaudRate = baudRate;
}

bool LidarDevice::EnsureS360Communicator() {
  if (_s360Communicator && _s360Communicator->IsOpen()) return true;

  if (!_s360Communicator) {
    std::unique_ptr<IControlTransport> transport;
    if (_lidarType == LT_TW360S_24_ETH) {
      transport = std::make_unique<UdpControlTransport>(
        _hostIPOrLidarIPForFilter, kControlLocalPort, _lidarIPOrPcapPath, kControlLidarPort);
    } else {
      if (_serialControlPort.empty()) {
        UnifiedLog("TW_ERR", "S360 control: serial control port not configured");
        return false;
      }
      transport = std::make_unique<SerialTransport>(_serialControlPort, _serialControlBaudRate);
    }
    _s360Communicator = S360Communicator::Create(std::move(transport));
  }

  if (!_s360Communicator->Open()) {
    if (_lidarType == LT_TW360S_24_ETH) {
      UnifiedLog("TW_ERR", "S24 UDP control: cannot open transport (remote 6000, local 5800)");
    }
    _s360Communicator.reset();
    return false;
  }

  BindSerialUpdateCallback();
  return true;
}

void LidarDevice::SetSerialDualPortFlag(bool dualPort) {
  _serialDualPort = dualPort;
  _serialOutputProtocol = dualPort ? SerialOutputProtocol::Mixed : SerialOutputProtocol::Platform;
  UnifiedLog("TW_INFO", dualPort ? "Serial port pipline: double-port" : "Serial port pipline: single-port");
}

bool LidarDevice::GetSerialDualPortFlag() const {
  return _serialDualPort;
}

void LidarDevice::SetSerialMixedPortConfig(const std::string &dataPort,
                                           const std::string &controlPort,
                                           int dataBaudRate,
                                           int controlBaudRate) {
  if (!_serialDualPort) {
    UnifiedLog("TW_ERR",
               "SetSerialMixedPortConfig: call SetSerialDualPortFlag(true) first");
    return;
  }
  if (dataPort.empty() || controlPort.empty()) {
    UnifiedLog("TW_ERR",
               "SetSerialMixedPortConfig: data/control port required");
    return;
  }
  const int resolvedDataBaud =
    dataBaudRate > 0 ? dataBaudRate : 2000000;
  const int resolvedControlBaud =
    controlBaudRate > 0 ? controlBaudRate : resolvedDataBaud;
  if (resolvedDataBaud <= 0 || resolvedControlBaud <= 0) {
    UnifiedLog("TW_ERR", "SetSerialMixedPortConfig: invalid baud rate");
    return;
  }
  _serialPortPath = dataPort;
  _serialBaudRate = resolvedDataBaud;
  SetSerialControlPort(controlPort, resolvedControlBaud);
  _serialOutputProtocol = SerialOutputProtocol::Mixed;
  BeginSerialReconfig();
  UnifiedLog("TW_INFO",
             "Serial output protocol locked: Mixed (via SetSerialMixedPortConfig)");
}

void LidarDevice::SetDoublePortPcfFrameTimeoutMargin(int timeoutMarginUs) {
  _doublePortPcfFrameTimeoutMarginUs = timeoutMarginUs > 0 ? timeoutMarginUs : 0;
  if (_serialOutputProtocol == SerialOutputProtocol::Mixed) {
    ApplyMixedFrameBufferConfig();
  }
}

void LidarDevice::ConfigureDataPortAssembler() {
  _dataPortAssembler.SetResolvePacketLengthHandler(
    [this](uint8_t pkgType, uint8_t echoMode) {
      return ResolveSerialPacketLength(pkgType, echoMode);
    });
  _dataPortAssembler.SetVerifyPointCloudCrcHandler(
    [](const uint8_t *data, size_t len) {
      return VerifySerialPointCloudCrc(data, len);
    });
  _dataPortAssembler.SetReportExceptionHandler(
    [this](TipsCode tipsCode, const char *message) {
      ReportException(Exception(tipsCode, message));
      CheckAndSetExceptionFlag();
    });
  _dataPortAssembler.SetCompletePacketHandler(
    [this](const uint8_t *data, size_t len, uint8_t pkgType) -> bool {
      if (pkgType == SERIAL_PACKET_TYPE_IMU ||
          pkgType == SERIAL_PACKET_TYPE_DIF) {
        return DispatchSerialAuxPackageFromBuffer(data, len);
      }
      if (_serialOutputProtocol == SerialOutputProtocol::Mixed && pkgType == SERIAL_PACKET_TYPE_POINT_CLOUD) {
        if (len < SERIAL_PACKET_IN_FRAME_OFFSET + 2) {
          return true;
        }
        const uint32_t packet_index =
          ResolveSerialPointCloudPacketIndex(data, len);
        // A 口仅奇数点云
        if ((packet_index & 1U) == 0U) {
          return true;
        }
        return EnqueueSortedPointCloud(data, len, pkgType);
      }
      return DispatchSerialPackageFromBuffer(data, len, pkgType);
    });
}

void LidarDevice::ConfigureControlPortPipeline() {
  _controlPortDataAssembler.SetResolvePacketLengthHandler(
    [this](uint8_t pkgType, uint8_t echoMode) {
      return ResolveSerialPacketLength(pkgType, echoMode);
    });
  _controlPortDataAssembler.SetVerifyPointCloudCrcHandler(
    [](const uint8_t *data, size_t len) {
      return VerifySerialPointCloudCrc(data, len);
    });
  _controlPortDataAssembler.SetReportExceptionHandler(
    [this](TipsCode tipsCode, const char *message) {
      ReportException(Exception(tipsCode, message));
      CheckAndSetExceptionFlag();
    });
  _controlPortDataAssembler.SetCompletePacketHandler(
    [this](const uint8_t *data, size_t len, uint8_t pkgType) -> bool {
      if (pkgType != SERIAL_PACKET_TYPE_POINT_CLOUD) {
        return true;
      }
      if (len < SERIAL_PACKET_IN_FRAME_OFFSET + 2) {
        return true;
      }
      const uint32_t packet_index =
        ResolveSerialPointCloudPacketIndex(data, len);
      // B 口仅偶数点云
      if ((packet_index & 1U) != 0U) {
        return true;
      }
      return EnqueueSortedPointCloud(data, len, pkgType);
    });
}

void LidarDevice::ConfigureMixedFrameBuffer() {
  _mixedFrameBuffer.SetIncompleteFrameHandler(
    [this](uint16_t frame_no, uint32_t filled_count, uint32_t expected_count) {
      std::ostringstream oss;
      oss << "Mixed frame incomplete: frame=" << frame_no
          << " filled=" << filled_count << "/" << expected_count;
      UnifiedLog("TW_WARN", oss.str());
    });
  _mixedFrameBuffer.SetPushRejectedHandler(
    [this](uint16_t frame_no, uint16_t in_frame_pkg) {
      std::ostringstream oss;
      oss << "Mixed frame buffer full, backpressure frame=" << frame_no
          << " pkg=" << in_frame_pkg;
      UnifiedLog("TW_WARN", oss.str());
      ReportException(Exception(TIPS_SERIAL_BUFFER_OVERFLOW, oss.str()));
      CheckAndSetExceptionFlag();
    });
  ApplyMixedFrameBufferConfig();
}

void LidarDevice::ApplyMixedFrameBufferConfig() {
  const int packets_per_frame = GetSerialPacketsPerFrame();
  if (packets_per_frame <= 0) {
    return;
  }

  SerialMixedFrameBufferConfig config;
  config.packetsPerFrame = static_cast<uint32_t>(packets_per_frame);
  config.frameRateHz = _lidarRingProfile.frameRateHz;
  config.frameTimeoutMarginUs = _doublePortPcfFrameTimeoutMarginUs;
  _mixedFrameBuffer.Configure(config);
}

bool LidarDevice::SetupMixedControlPortIo() {
  if (_serialControlPort.empty()) {
    UnifiedLog("TW_ERR", "SetupMixedControlPortIo: control port is empty");
    return false;
  }

  ConfigureControlPortPipeline();
  ConfigureMixedFrameBuffer();
  _mixedFrameBuffer.Reset();

  if (_controlPortIo.IsOpen()) {
    _controlPortIo.Close();
  }
  if (!_controlPortIo.Open(_serialControlPort, _serialControlBaudRate)) {
    UnifiedLog("TW_ERR",
               "SetupMixedControlPortIo: failed to open " + _serialControlPort);
    return false;
  }

  _controlPortDataAssembler.Reset();
  _serialMixedPipelineReady = true;
  UnifiedLog("TW_INFO",
             "SetupMixedControlPortIo: B-port point-cloud direct assembler");
  return true;
}

bool LidarDevice::SetupSerialReceivePipeline() {
  if (!IsSerialLidarType(_lidarType)) {
    return true;
  }

  ConfigureDataPortAssembler();

  if (_serialPortPath.empty() || _serialBaudRate <= 0) {
    UnifiedLog("TW_ERR",
               "SetupSerialReceivePipeline: SetSerialDataPort / Mixed config required");
    return false;
  }

  const int baud = _serialBaudRate;

  if (_serialReceivePipelineReady && _dataPortIo.IsOpen() && _dataPortIo.PortPath() == _serialPortPath && _dataPortIo.BaudRate() == baud) {
    _dataPortAssembler.Reset();
  } else {
    TeardownSerialReceivePipeline();

    if (!_dataPortIo.Open(_serialPortPath, baud)) {
      UnifiedLog("TW_ERR",
                 "SetupSerialReceivePipeline: failed to open data port " + _serialPortPath);
      return false;
    }

    _dataPortAssembler.Reset();
    _serialReceivePipelineReady = true;
  }

  if (_serialOutputProtocol == SerialOutputProtocol::Mixed) {
    if (!SetupMixedControlPortIo()) {
      TeardownSerialReceivePipeline();
      return false;
    }
  }

  std::ostringstream oss;
  oss << "Serial receive pipeline ready: protocol="
      << SerialOutputProtocolName(_serialOutputProtocol) << " port="
      << _serialPortPath << " baud=" << baud;
  UnifiedLog("TW_INFO", oss.str());
  return true;
}

void LidarDevice::TeardownSerialReceivePipeline() {
  _dataPortAssembler.Reset();
  _dataPortIo.Close();
  _controlPortDataAssembler.Reset();
  _controlPortIo.Close();
  _mixedFrameBuffer.Reset();
  _serialReceivePipelineReady = false;
  _serialMixedPipelineReady = false;
}

uint32_t LidarDevice::ResolveSerialPointCloudPacketIndex(const uint8_t *data,
                                                         size_t len) const {
  return ResolveSerialPointCloudGlobalIndex(
    data, len, static_cast<uint32_t>(GetSerialPacketsPerFrame()));
}

bool LidarDevice::EnqueueSortedPointCloud(const uint8_t *data, size_t len,
                                          uint8_t pkgType) {
  if (len < SERIAL_PACKET_IN_FRAME_OFFSET + 2) {
    return true;
  }
  return _mixedFrameBuffer.Push(data, len, pkgType);
}

bool LidarDevice::DispatchSerialPackageFromBuffer(const uint8_t *data,
                                                  size_t len,
                                                  uint8_t pkgType) {
  auto pkg = _packageList.PopFreePackage();
  if (!pkg) {
    pkg = _packageList.PopPackage();
    if (pkg) {
      ReportException(Exception(
        TIPS_SERIAL_POOL_FALLBACK,
        "serial rx pool fallback: dropped oldest queued packet"));
    }
  }
  if (!pkg) {
    ReportException(Exception(
      TIPS_SERIAL_POOL_BLOCKED,
      "serial rx pool exhausted, waiting for free package"));
    CheckAndSetExceptionFlag();
    return false;
  }
  memcpy(pkg->m_szData, data, len);
  pkg->m_length = static_cast<int>(len);
  DispatchSerialPackage(pkg, pkgType);
  return true;
}

bool LidarDevice::DispatchSerialAuxPackageFromBuffer(const uint8_t *data,
                                                     size_t len) {
  auto pkg = AcquireSerialAuxPackage();
  if (!pkg) {
    ReportException(Exception(
      TIPS_SERIAL_POOL_BLOCKED,
      "serial aux pool exhausted, waiting for free package"));
    CheckAndSetExceptionFlag();
    return false;
  }
  memcpy(pkg->m_szData, data, len);
  pkg->m_length = static_cast<int>(len);
  DispatchSerialAuxPackage(pkg);
  return true;
}

void LidarDevice::ReadFromSerialDataPortThread() {
  if (!_serialReceivePipelineReady && !SetupSerialReceivePipeline()) {
    UnifiedLog("TW_ERR", "ReadFromSerialDataPortThread: pipeline not ready");
    return;
  }
  if (!_dataPortIo.IsOpen()) {
    UnifiedLog("TW_ERR", "ReadFromSerialDataPortThread: data port is not open");
    return;
  }

  std::vector<uint8_t> read_buf(SERIAL_DATA_RX_BUFFER_SIZE);
  bool pool_blocked = false;
  bool was_pool_blocked = false;
  auto backpressure_since = std::chrono::steady_clock::time_point{};

  while (_run) {
    if (!pool_blocked) {
      const int n = _dataPortIo.Read(read_buf.data(),
                                     static_cast<int>(read_buf.size()));
      if (n > 0) {
        pool_blocked =
          !_dataPortAssembler.Feed(read_buf.data(), static_cast<size_t>(n));
      } else if (n <= 0) {
        pool_blocked = !_dataPortAssembler.Feed(nullptr, 0);
        if (!pool_blocked) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    } else {
      pool_blocked = !_dataPortAssembler.Feed(nullptr, 0);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (pool_blocked && !was_pool_blocked) {
      backpressure_since = std::chrono::steady_clock::now();
    } else if (!pool_blocked && was_pool_blocked && backpressure_since != std::chrono::steady_clock::time_point{}) {
      const auto blocked_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - backpressure_since)
                                .count();
      if (blocked_ms >= 200) {
        _dataPortIo.PurgeReceiveBuffer();
        _dataPortAssembler.Reset();
      }
      backpressure_since = {};
    }
    was_pool_blocked = pool_blocked;
  }
}

void LidarDevice::ReadFromSerialControlThread() {
  if (!_serialMixedPipelineReady) {
    UnifiedLog("TW_ERR", "ReadFromSerialControlThread: mixed pipeline not ready");
    return;
  }
  if (!_controlPortIo.IsOpen()) {
    UnifiedLog("TW_ERR", "ReadFromSerialControlThread: B port is not open");
    return;
  }

  std::vector<uint8_t> read_buf(SERIAL_DATA_RX_BUFFER_SIZE);
  bool pool_blocked = false;
  bool was_pool_blocked = false;
  auto backpressure_since = std::chrono::steady_clock::time_point{};

  while (_run) {
    if (!pool_blocked) {
      const int n = _controlPortIo.Read(read_buf.data(),
                                        static_cast<int>(read_buf.size()));
      if (n > 0) {
        pool_blocked = !_controlPortDataAssembler.Feed(
          read_buf.data(), static_cast<size_t>(n));
      } else if (n <= 0) {
        pool_blocked = !_controlPortDataAssembler.Feed(nullptr, 0);
        if (!pool_blocked) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    } else {
      pool_blocked = !_controlPortDataAssembler.Feed(nullptr, 0);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (pool_blocked && !was_pool_blocked) {
      backpressure_since = std::chrono::steady_clock::now();
    } else if (!pool_blocked && was_pool_blocked && backpressure_since != std::chrono::steady_clock::time_point{}) {
      const auto blocked_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - backpressure_since)
                                .count();
      if (blocked_ms >= 200) {
        _controlPortIo.PurgeReceiveBuffer();
        _controlPortDataAssembler.Reset();
      }
      backpressure_since = {};
    }
    was_pool_blocked = pool_blocked;
  }
}

void LidarDevice::DecodeAuxThread() {
  // IMU/DIF 与点云解算并行；回调可能与 OnPointCloud 并发，观察者需自行保证线程安全。
  while (_run) {
    if (_auxPackageList.Size() <= 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    UDPPackage::Ptr pkg = _auxPackageList.PopPackage();
    if (!pkg) {
      continue;
    }
    DecodeImp(pkg);
    _auxPackageList.PushFreePackage(pkg);
  }
}

bool LidarDevice::IsDataPortOpen() const {
#ifdef _WIN32
  return _hSerial != INVALID_HANDLE_VALUE;
#else
  return _serialFd >= 0;
#endif
}

void LidarDevice::ResetSerialRingState() {
  _lidarRingProfile = LidarRingProfile{};
  _lidarRingProfile.ringType = 0xFFFF;
  _serialConnectPhase = SERIAL_CONNECT_IDLE;
  _serialPcFrameFirstTpValid = false;
  _serialPcFrameCount = 0;
  _serialPcRateHz = 0.f;
  _serialPcRateValid = false;
}

bool LidarDevice::ApplyRingTypeFromDIF(uint16_t ringType) {
  if (!UsesS360DeviceProfile(_lidarType)) {
    return true;
  }

  if (_lidarRingProfile.locked && _lidarRingProfile.ringType == ringType) {
    return true;
  }

  RingTypeParams params;
  if (!SerialRingTypeConfig::Instance().GetRingTypeParams(_lidarType, ringType,
                                                          params)) {
    UnifiedLog("TW_ERR", "ApplyRingTypeFromDIF: unknown ringType=" + std::to_string(ringType));
    return false;
  }

  _lidarRingProfile.ringType = ringType;
  _lidarRingProfile.label = params.label;
  _lidarRingProfile.frameRateHz = params.frameRateHz;
  _lidarRingProfile.packetsPerFrame = params.packetsPerFrame;
  _lidarRingProfile.verticalFov = params.verticalFOV;
  _lidarRingProfile.locked = true;
  _packets_per_frame_in_theory = params.packetsPerFrame;
  _serialConnectPhase = SERIAL_CONNECT_RUNNING;
  ResetFrameBoundaryState();

  if (IsS24BProtocol(_lidarType)) {
    ApplyS24BAngleTablesByFov(_lidarRingProfile.verticalFov);
  }

  std::ostringstream oss;
  oss << "[LidarRing] applied from DIF: ringType=" << ringType
      << " label=" << params.label << " frameRateHz=" << params.frameRateHz
      << " packetsPerFrame=" << params.packetsPerFrame
      << " verticalFov=" << params.verticalFOV;
  UnifiedLog("TW_INFO", oss.str());
  if (_lidarObserver) {
    _lidarObserver->OnSerialRingTypeApplied(_lidarInfo, params.label);
  }
  if (_serialOutputProtocol == SerialOutputProtocol::Mixed) {
    ApplyMixedFrameBufferConfig();
  }
  return true;
}

void LidarDevice::ApplyS24BAngleTablesByFov(int verticalFov) {
  const float *vert_table = (verticalFov == 1) ? m_verticalChannelAngle_S360_B_24_deg1 : m_verticalChannelAngle_S360_B_24_deg0;
  for (int i = 0; i < 24; i++) {
    m_verticalChannelAngle_TW360[i] = vert_table[i];
    const double vA = m_verticalChannelAngle_TW360[i] + m_verticalOffset;
    m_verticalChannelAngle_TW360S_24_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_TW360S_24_sin_vA_RA[i] = sin(vA * m_calRA);
  }
}

float LidarDevice::GetS24BHorizontalChannelAngle(int ch) const {
  if (ch < 0 || ch >= 24) {
    return 0.f;
  }
  const int fov = _lidarRingProfile.locked ? _lidarRingProfile.verticalFov : 0;
  return (fov == 1) ? m_horizontalChannelAngle_S360_B_24_deg1[ch] : m_horizontalChannelAngle_S360_B_24_deg0[ch];
}

int LidarDevice::GetSerialPacketsPerFrame() const {
  if (_lidarRingProfile.locked) {
    return _lidarRingProfile.packetsPerFrame;
  }
  return 0;
}

bool LidarDevice::IsLidarRingProfileLocked() const {
  return UsesS360DeviceProfile(_lidarType) && _lidarRingProfile.locked;
}

bool LidarDevice::CalculateFrameBoundaryForSerial(const char *serialData,
                                                  void *maxAngle, int p1,
                                                  int p2, int c1, int c2) {
  const int totalPackets = GetSerialPacketsPerFrame();
  if (totalPackets <= 0) {
    return false;
  }
  return CalculateFrameBoundaryEx(serialData, maxAngle, totalPackets, p1, p2, c1,
                                  c2);
}

// TW360 查询诊断项目
void LidarDevice::QueryDiagValue() {
  if (IsTw360LidarType(_lidarType)) {
    for (int i = 63; i >= 0; i--) {
      if (_diag_namelist[i] == "")
        continue;
        // TW_INFO << _diag_namelist[i] << ": " << _diag_lastFrame.diagValue[i]
        //         << std::endl;
#ifdef __linux__
      SPDLOG_INFO("{}: {:.2f}", _diag_namelist[i], _diag_lastFrame.diagValue[i]);
#endif
    }
  } else if (UsesS360DeviceProfile(_lidarType)) {
    for (int i = 31; i >= 0; i--) {
      if (_diag_namelist[i] == "")
        continue;
      // 帧率窗口未凑齐前值为 0，跳过该项避免误打 ERROR: Frame Rate Fault: 0.00
      if (i == 28 && !_serialPcRateValid)
        continue;
        // TW_INFO << _diag_namelist[i] << ": " << _diag_lastFrame.diagValue[i]
        //         << std::endl;
#ifdef __linux__
      SPDLOG_INFO("{}: {:.2f}", _diag_namelist[i], _diag_lastFrame.diagValue[i]);
#endif
    }
  }
}

bool LidarDevice::WaitForFreshDif(int timeout_ms) {
  using clock = std::chrono::steady_clock;
  const auto deadline = clock::now() + std::chrono::milliseconds(timeout_ms);
  while (true) {
    if (_isLidarReady && (IsTw360LidarType(_lidarType) ? m_TW360Status : 1)) {
      const int stale_ms = UsesS360DeviceProfile(_lidarType) ? 2000 : 200;
      if (CalNowTime() - _receivedDIFstamp < static_cast<uint64_t>(stale_ms)) {
        return true;
      }
    }
    if (clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

// TW360 查询温度
std::string LidarDevice::QueryTempValue() {
  if (!IsTw360LidarType(_lidarType) && !UsesS360DeviceProfile(_lidarType)) {
    return "";
  }
  if (!WaitForFreshDif(kQueryTimeoutMs)) {
    UnifiedLog("TW_ERR", "QueryTempValue: DIF timeout");
    return "";
  }

  int indices[3] = {18, 19, 23};
  if (IsTw360LidarType(_lidarType)) {
    indices[0] = 40;
    indices[1] = 42;
    indices[2] = 47;
  }
  std::ostringstream oss;
  for (int n = 0; n < 3; ++n) {
    const int i = indices[n];
    if (i < 0 || i >= static_cast<int>(_diag_namelist.size()) || _diag_namelist[i].empty()) {
      continue;
    }
    if (oss.tellp() > 0) {
      oss << '\n';
    }
    oss << _diag_namelist[i] << ": " << _diag_lastFrame.diagValue[i];
    // TW_INFO << _diag_namelist[i] << ": " << _diag_lastFrame.diagValue[i]
    //         << std::endl;
#ifdef __linux__
    SPDLOG_INFO("{}: {}", _diag_namelist[i], _diag_lastFrame.diagValue[i]);
    SAFE_SPDLOG_INFO("test_logger", "{}: {}", _diag_namelist[i],
                     _diag_lastFrame.diagValue[i]);
#endif
  }
  return oss.str();
}

// 有 DIF 版本字段的型号都返回。串口（含网口 S24）用主板/数据板名称，其余用 PS/PL。
std::string LidarDevice::QueryBoardVersion() {
  const bool serial_profile = UsesS360DeviceProfile(_lidarType);
  if (!WaitForFreshDif(kQueryTimeoutMs)) {
    UnifiedLog("TW_ERR", "QueryBoardVersion: DIF timeout");
    return "";
  }
  if (IsTw360LidarType(_lidarType) && _diag_lastFrame.deviceType != 10) {
    return "";
  }
  if (_diag_lastFrame.psVersion.empty() && _diag_lastFrame.plVersion.empty()) {
    return "";
  }

  const char *ps_name = serial_profile ? "MainBoardVersion" : "psVersion";
  const char *pl_name = serial_profile ? "DataBoardVersion" : "plVersion";

  TW_INFO << ps_name << ": " << _diag_lastFrame.psVersion << std::endl;
  TW_INFO << pl_name << ": " << _diag_lastFrame.plVersion << std::endl;
#ifdef __linux__
  SPDLOG_INFO("{}: {}, {}: {}", ps_name, _diag_lastFrame.psVersion, pl_name,
              _diag_lastFrame.plVersion);
  SAFE_SPDLOG_INFO("test_logger", "{}: {}, {}: {}", ps_name,
                   _diag_lastFrame.psVersion, pl_name,
                   _diag_lastFrame.plVersion);
#endif

  std::ostringstream oss;
  oss << ps_name << ": " << _diag_lastFrame.psVersion << '\n'
      << pl_name << ": " << _diag_lastFrame.plVersion;
  return oss.str();
}

// 串口型号查询主板/数据板内部版本
std::string LidarDevice::QueryInternalBoardVersion() {
  if (!UsesS360DeviceProfile(_lidarType)) {
    return "";
  }
  if (!WaitForFreshDif(kQueryTimeoutMs)) {
    UnifiedLog("TW_ERR", "QueryInternalBoardVersion: DIF timeout");
    return "";
  }

  TW_INFO << "MainBroadInternalVersion"
          << ": " << _diag_lastFrame.main_internal_version << std::endl;
  TW_INFO << "DataBroadInternalVersion"
          << ": " << _diag_lastFrame.data_internal_version << std::endl;
#ifdef __linux__
  SPDLOG_INFO("MainBoardInternalVersion: {}, DataBoardInternalVersion: {}",
              _diag_lastFrame.main_internal_version,
              _diag_lastFrame.data_internal_version);
  SAFE_SPDLOG_INFO("test_logger",
                   "MainBoardInternalVersion: {}, DataBoardInternalVersion: {}",
                   _diag_lastFrame.main_internal_version,
                   _diag_lastFrame.data_internal_version);
#endif
  if (_diag_lastFrame.main_internal_version.empty() && _diag_lastFrame.data_internal_version.empty()) {
    return "";
  }
  std::ostringstream oss;
  oss << "MainBroadInternalVersion: " << _diag_lastFrame.main_internal_version
      << "\nDataBroadInternalVersion: " << _diag_lastFrame.data_internal_version;
  return oss.str();
}

// TW360 查询SN码
std::string LidarDevice::QuerySNCode() {
  std::string sn;
  if (IsTw360LidarType(_lidarType) || _lidarType == LT_TW360S_24_ETH || _lidarType == LT_ScopeX) {
    if (!WaitForFreshDif(kQueryTimeoutMs)) {
      UnifiedLog("TW_ERR", "QuerySNCode: DIF timeout");
      return "";
    }
    sn = _diag_lastFrame.SNCode;
    TW_INFO << "SN code"
            << ": " << sn << std::endl;
#ifdef __linux__
    SPDLOG_INFO("SN code: {}", sn);
    SAFE_SPDLOG_INFO("test_logger", "SN code: {}", sn);
#endif
    return sn;
  }
  if (!IsSerialLidarType(_lidarType)) {
    return "";
  }

  constexpr size_t kSnOffset = 24;
  constexpr size_t kSnLen = 21;
  if (!EnsureS360Communicator()) {
    UnifiedLog("TW_ERR", "QuerySNCode: serial communicator unavailable");
    return "";
  }
  std::vector<uint8_t> work_params;
  if (!_s360Communicator->QueryLidarInfo(work_params, kQueryTimeoutMs, 1)) {
    UnifiedLog("TW_ERR", "QuerySNCode: QueryLidarInfo failed");
    return "";
  }
  if (work_params.size() < kSnOffset + kSnLen) {
    UnifiedLog("TW_ERR", "QuerySNCode: work params too short for SN");
    return "";
  }
  sn.assign(reinterpret_cast<const char *>(work_params.data() + kSnOffset),
            kSnLen);
  const size_t nul_pos = sn.find('\0');
  if (nul_pos != std::string::npos) {
    sn.resize(nul_pos);
  }
  while (!sn.empty() && sn.back() == ' ') {
    sn.pop_back();
  }
  {
    std::lock_guard<std::mutex> lock(_mutex);
    _diag_lastFrame.SNCode = sn;
  }

  TW_INFO << "SN code"
          << ": " << sn << std::endl;
#ifdef __linux__
  SPDLOG_INFO("SN code: {}", sn);
  SAFE_SPDLOG_INFO("test_logger", "SN code: {}", sn);
#endif
  return sn;
}

// TW360 查询工作模式
std::string LidarDevice::QueryWorkMode() {
  if (!UsesTw360ControlProtocol(_lidarType) && !UsesS360DeviceProfile(_lidarType)) {
    return "";
  }
  if (!WaitForFreshDif(kQueryTimeoutMs)) {
    UnifiedLog("TW_ERR", "QueryWorkMode: DIF timeout");
    return "";
  }
  const auto it = _lidar_workmodelist.find(_diag_lastFrame.workMode);
  if (it == _lidar_workmodelist.end() || it->second.empty()) {
    return "";
  }
  TW_INFO << "WorkMode"
          << ": " << it->second << std::endl;
#ifdef __linux__
  SPDLOG_INFO("WorkMode: {}", it->second);
  SAFE_SPDLOG_INFO("test_logger", "WorkMode: {}", it->second);
#endif
  return it->second;
}

// TW360 查询网络配置参数
void LidarDevice::QueryNetInfo() {
  TW_INFO << "local_addr"
          << ": " << _diag_lastFrame.local_addr << std::endl;
  TW_INFO << "send_addr"
          << ": " << _diag_lastFrame.send_addr << std::endl;
  TW_INFO << "local_gateway"
          << ": " << _diag_lastFrame.local_gateway << std::endl;
  TW_INFO << "local_subnet_mask"
          << ": " << _diag_lastFrame.local_subnet_mask << std::endl;
  TW_INFO << "send_port_PCF"
          << ": " << _diag_lastFrame.send_port_PCF << std::endl;
  TW_INFO << "send_port_DIF"
          << ": " << _diag_lastFrame.send_port_DIF << std::endl;
  TW_INFO << "send_port_IMU"
          << ": " << _diag_lastFrame.send_port_IMU << std::endl;
#ifdef __linux__
  SPDLOG_INFO(
    "local_addr: {}, send_addr: {}, local_gateway: {}, local_subnet_mask: "
    "{}, send_port_PCF: {}, send_port_DIF: {}, send_port_IMU: {}",
    _diag_lastFrame.local_addr, _diag_lastFrame.send_addr,
    _diag_lastFrame.local_gateway, _diag_lastFrame.local_subnet_mask,
    _diag_lastFrame.send_port_PCF, _diag_lastFrame.send_port_DIF,
    _diag_lastFrame.send_port_IMU);
#endif
}

// 主机侧 SetXYZ* 外参（雷达表内外参走 QueryLidarExtrinsic）
void LidarDevice::QueryExtrinsic(ExtrinsicParams &params) {
  params.x = m_transformMoveX;
  params.y = m_transformMoveY;
  params.z = m_transformMoveZ;
  params.roll = m_transformRotateX;
  params.pitch = m_transformRotateY;
  params.yaw = m_transformRotateZ;

  TW_INFO << "m_move_enabled"
          << ": " << m_move_enabled << std::endl;
  TW_INFO << "extrinsic_x"
          << ": " << m_transformMoveX << std::endl;
  TW_INFO << "extrinsic_y"
          << ": " << m_transformMoveY << std::endl;
  TW_INFO << "extrinsic_z"
          << ": " << m_transformMoveZ << std::endl;
  TW_INFO << "m_rotate_enabled"
          << ": " << m_rotate_enabled << std::endl;
  TW_INFO << "extrinsic_roll"
          << ": " << m_transformRotateX << std::endl;
  TW_INFO << "extrinsic_pitch"
          << ": " << m_transformRotateY << std::endl;
  TW_INFO << "extrinsic_yaw"
          << ": " << m_transformRotateZ << std::endl;
#ifdef __linux__
  SPDLOG_INFO("extrinsic_x:{}, extrinsic_y:{}, extrinsic_z:{}, "
              "extrinsic_roll:{}, extrinsic_pitch:{}, extrinsic_yaw:{}",
              m_transformMoveX, m_transformMoveY, m_transformMoveZ,
              m_transformRotateX, m_transformRotateY, m_transformRotateZ);
#endif
}

// TW360 查询 主板/数据版 硬件版本号
void LidarDevice::QueryHardwareVersion(uint32_t &main_hardware_version,
                                       uint32_t &data_hardware_version) {
  uint32_t main_hw = 0;
  uint32_t data_hw = 0;
  uint32_t transceiver_hw = 0;
  bool valid = false;
  bool is_serial = false;
  {
    std::lock_guard<std::mutex> lock(_mutex);
    if (IsTw360LidarType(_lidarType)) {
      main_hw = _diag_lastFrame.main_hardware_version;
      data_hw = _diag_lastFrame.data_hardware_version;
      valid = true;
    } else if (_isLidarReady && UsesS360DeviceProfile(_lidarType)) {
      main_hw = _diag_lastFrame.main_hardware_version;
      data_hw = _diag_lastFrame.data_hardware_version;
      transceiver_hw = _diag_lastFrame.transceiver_hardware_version;
      valid = true;
      is_serial = true;
    }
  }
  if (!valid) {
    return;
  }

  main_hardware_version = main_hw;
  data_hardware_version = data_hw;
  TW_INFO << "Main_hardware_version"
          << ": " << main_hw << std::endl;
  TW_INFO << "Data_hardware_version"
          << ": " << data_hw << std::endl;
#ifdef __linux__
  SPDLOG_INFO("Main_hardware_version: {}", main_hw);
  SPDLOG_INFO("Data_hardware_version: {}", data_hw);
#endif
  if (is_serial) {
    TW_INFO << "Transceiver_hardware_version"
            << ": " << transceiver_hw << std::endl;
#ifdef __linux__
    SPDLOG_INFO("Transceiver_hardware_version: {}", transceiver_hw);
#endif
  }
}

// TW360 查询协议类型
int LidarDevice::QueryProtocolType() {
  while (!QueryDIFInitStatus()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  int protocalType = static_cast<int>(_diag_lastFrame.protocalType);
  TW_INFO << "Protocal Type"
          << ": " << protocalType << std::endl;
#ifdef __linux__
  SPDLOG_INFO("Protocal Type: {}", protocalType);
#endif
  return protocalType;
}

// TW360 查询DIF初始化状态
bool LidarDevice::QueryDIFInitStatus(int lidarReadyTimes) {
  if (_isLidarReady && (IsTw360LidarType(_lidarType) ? m_TW360Status : 1)) {
    if (lidarReadyTimes > 0) {
      if (_lidarReadyTimes < lidarReadyTimes) {
        _lidarReadyTimes++;
        return false;
      } else
        _lidarReadyTimes = 0;
    }

    uint64_t nowTime = CalNowTime();

    int timeout = 200; // TW360 报警阈值为200ms S360为2000ms
    if (UsesS360DeviceProfile(_lidarType)) {
      timeout = 2000;
    }
    if (nowTime - _receivedDIFstamp < timeout) // 如果接收到的DIF的时间与现在时间差小于200ms，即收到最新的DIF数据
    {
      // TW_INFO << "Dif data validation passed: data is valid and up-to-date "
      //            "(timestamp = "
      //         << _receivedDIFstamp << " ms, current time:" << nowTime << "
      //         ms)"
      //         << std::endl;
#ifdef __linux__
      SPDLOG_INFO("Dif data validation passed: data is valid and up-to-date "
                  "(timestamp = {} ms, current time: {} ms)",
                  _receivedDIFstamp, nowTime);
#endif
      return true;
    } else {
      TW_INFO << "Dif data validation failed: data is valid but not up-to-date "
                 "(timestamp = "
              << _receivedDIFstamp << " ms, current time:" << nowTime << " ms)"
              << std::endl;
#ifdef __linux__
      SPDLOG_WARN("Dif data validation failed: data is valid but not "
                  "up-to-date (timestamp = {} ms, current time: {} ms)",
                  _receivedDIFstamp, nowTime);
#endif
    }
  } else {
    ReportException(Exception(TIPS_DIF_INIT, "DIF data not received yet or LIDAR not "
                                             "ready, please query again later."));
    _lidarReadyTimes = 0;
  }
  return false;
}

bool LidarDevice::QueryLidarRingType(uint16_t &ringType, int timeout_ms) {
  ringType = 0xFFFF;
  if (!UsesS360DeviceProfile(_lidarType)) {
    UnifiedLog("TW_ERR", "QueryLidarRingType: serial lidar only");
    return false;
  }
  const int wait_ms = timeout_ms > 0 ? timeout_ms : 3000;
  if (!WaitForFreshDif(wait_ms)) {
    UnifiedLog("TW_ERR", "QueryLidarRingType: DIF timeout");
    return false;
  }
  uint16_t from_dif = 0xFFFF;
  {
    std::lock_guard<std::mutex> lock(_mutex);
    from_dif = _diag_lastFrame.ringType;
  }
  ringType = from_dif;
  UnifiedLog("TW_INFO", "QueryLidarRingType: ringType=" + std::to_string(ringType) + " (from DIF byte[5])");
  return true;
}

bool LidarDevice::IsFrameInValid() const {
  return _isFrameInValid;
}

void LidarDevice::Play(bool play) {
  _play.store(play);
}

void LidarDevice::InitBasicVariables() {
  if (_lidarType == LT_Tensor16 || _lidarType == LT_Tensor32 || _lidarType == LT_Scope192 || _lidarType == LT_TempoA1 || _lidarType == LT_ScopeMini || _lidarType == LT_TempoA2 || _lidarType == LT_TempoA3 || _lidarType == LT_Tensor48_Depth || _lidarType == LT_Scope256_Depth)
    _isLidarReady =
      true; // 对于没有DIF帧的这些型号，_isLidarReady置为true可以在不解析DIF帧的情况下正常回调
  // transform

  m_transformMoveX = 0;
  m_transformMoveY = 0;
  m_transformMoveZ = 0;

  // Scope-192
  m_skewing_sin_scope[0] = sin(m_skewing_scope_Angle_Correct[0] * m_calRA);
  m_skewing_sin_scope[1] = sin(m_skewing_scope_Angle_Correct[1] * m_calRA);
  m_skewing_sin_scope[2] = sin(m_skewing_scope_Angle_Correct[2] * m_calRA);

  m_skewing_cos_scope[0] = cos(m_skewing_scope_Angle_Correct[0] * m_calRA);
  m_skewing_cos_scope[1] = cos(m_skewing_scope_Angle_Correct[1] * m_calRA);
  m_skewing_cos_scope[2] = cos(m_skewing_scope_Angle_Correct[2] * m_calRA);

  for (int i = 0; i < 64; i++) {
    double vA = m_verticalChannelAngle_Scope64[i];
    m_verticalChannelAngle_Scope64_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_Scope64_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // Scope-Mini-A2-192
  m_skewing_sin_scopeMiniA2_192[0] =
    sin(m_skewing_scopeMiniA2_Angle_Correct[0] * m_calRA);
  m_skewing_sin_scopeMiniA2_192[1] =
    sin(m_skewing_scopeMiniA2_Angle_Correct[1] * m_calRA);
  m_skewing_sin_scopeMiniA2_192[2] =
    sin(m_skewing_scopeMiniA2_Angle_Correct[2] * m_calRA);

  m_skewing_cos_scopeMiniA2_192[0] =
    cos(m_skewing_scopeMiniA2_Angle_Correct[0] * m_calRA);
  m_skewing_cos_scopeMiniA2_192[1] =
    cos(m_skewing_scopeMiniA2_Angle_Correct[1] * m_calRA);
  m_skewing_cos_scopeMiniA2_192[2] =
    cos(m_skewing_scopeMiniA2_Angle_Correct[2] * m_calRA);

  for (int i = 0; i < 64; i++) {
    double vA = m_verticalChannelAngle_Scope64_A2[i];
    m_verticalChannelAngle_ScopeMiniA2_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_ScopeMiniA2_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // FocusB1
  m_skewing_sin_Focus[0] = sin(m_skewing_Focus_Angle_Correct[0] * m_calRA);
  m_skewing_sin_Focus[1] = sin(m_skewing_Focus_Angle_Correct[1] * m_calRA);
  m_skewing_sin_Focus[2] = sin(m_skewing_Focus_Angle_Correct[2] * m_calRA);

  m_skewing_cos_Focus[0] = cos(m_skewing_Focus_Angle_Correct[0] * m_calRA);
  m_skewing_cos_Focus[1] = cos(m_skewing_Focus_Angle_Correct[1] * m_calRA);
  m_skewing_cos_Focus[2] = cos(m_skewing_Focus_Angle_Correct[2] * m_calRA);

  for (int i = 0; i < 64; i++) {
    double vA = m_verticalChannelAngle_Focus[i];
    m_verticalChannelAngle_Focus_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_Focus_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // TSP03-32
  m_skewing_sin_tsp[0] = sin(m_skewing_tsp_Angle[0] * m_calRA);
  m_skewing_sin_tsp[1] = sin(m_skewing_tsp_Angle[1] * m_calRA); //-6.0

  m_skewing_cos_tsp[0] = cos(m_skewing_tsp_Angle[0] * m_calRA);
  m_skewing_cos_tsp[1] = cos(m_skewing_tsp_Angle[1] * m_calRA);

  for (int i = 0; i < 16; i++) {
    double vA = m_verticalChannelsAngle_Tensor16[i];
    m_verticalChannelAngle16_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle16_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // Duetto
  for (int i = 0; i < 16; i++) {
    double vA_L = m_verticalChannelsAngle_Duetto16L[i];
    m_verticalChannelAngle_Duetto16L_cos_vA_RA[i] = cos(vA_L * m_calRA);
    m_verticalChannelAngle_Duetto16L_sin_vA_RA[i] = sin(vA_L * m_calRA);

    double vA_R = m_verticalChannelsAngle_Duetto16R[i];
    m_verticalChannelAngle_Duetto16R_cos_vA_RA[i] = cos(vA_R * m_calRA);
    m_verticalChannelAngle_Duetto16R_sin_vA_RA[i] = sin(vA_R * m_calRA);
  }
  double DuettoA_Elevation = -4.5;
  double DuettoB_Elevation = 0.0;
  double DuettoC_Elevation = 4.5;
  m_skewing_sin_duetto[0] = sin(DuettoA_Elevation * m_calRA);
  m_skewing_sin_duetto[1] = sin(DuettoB_Elevation * m_calRA);
  m_skewing_sin_duetto[2] = sin(DuettoC_Elevation * m_calRA);
  m_skewing_cos_duetto[0] = cos(DuettoA_Elevation * m_calRA);
  m_skewing_cos_duetto[1] = cos(DuettoB_Elevation * m_calRA);
  m_skewing_cos_duetto[2] = cos(DuettoC_Elevation * m_calRA);
  m_rotate_duetto_sinL = sin(m_leftMoveAngle * m_calRA);  //
  m_rotate_duetto_cosL = cos(m_leftMoveAngle * m_calRA);  //
  m_rotate_duetto_sinR = sin(m_rightMoveAngle * m_calRA); //
  m_rotate_duetto_cosR = cos(m_rightMoveAngle * m_calRA); //

  // LT_Tensor48
  for (int i = 0; i < 16; i++) {
    double vA_L = m_verticalChannelsAngle_TSP48[i];
    m_verticalChannelAngle_TSP48_cos_vA_RA[i] = cos(vA_L * m_calRA);
    m_verticalChannelAngle_TSP48_sin_vA_RA[i] = sin(vA_L * m_calRA);
  }
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_tsp48[i] = sin(m_skewing_tsp48_Angle[i] * m_calRA);
    m_skewing_cos_tsp48[i] = cos(m_skewing_tsp48_Angle[i] * m_calRA);
  }

  // LT_Scope256
  for (int i = 0; i < 64; i++) {
    double vA_L = m_verticalChannelsAngle_SCP256L[i] + m_scp256OffsetVerAngleL;
    m_verticalChannelAngle_scp256L_sin_vA_RA[i] = sin(vA_L * m_calRA);
    m_verticalChannelAngle_scp256L_cos_vA_RA[i] = cos(vA_L * m_calRA);

    double vA_R = m_verticalChannelsAngle_SCP256R[i] + m_scp256OffsetVerAngleR;
    m_verticalChannelAngle_scp256R_sin_vA_RA[i] = sin(vA_R * m_calRA);
    m_verticalChannelAngle_scp256R_cos_vA_RA[i] = cos(vA_R * m_calRA);
  }
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_scp256[i] = sin(m_scp256MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_scp256[i] = cos(m_scp256MirrorABCAmend[i] * m_calRA);
  }
  m_rotate_scp256L_sin = sin(m_scp256MoveAngleL * m_calRA);
  m_rotate_scp256L_cos = cos(m_scp256MoveAngleL * m_calRA);
  m_rotate_scp256R_sin = sin(m_scp256MoveAngleR * m_calRA);
  m_rotate_scp256R_cos = cos(m_scp256MoveAngleR * m_calRA);

  // LT_Scope128  LT_Scope_G
  for (int i = 0; i < 32; i++) {
    m_verticalChannelsAngle_SCP128P[i] = m_verticalChannelsAngle_SCP128P_v2[i];
    m_verticalChannelsAngle_SCP128N[i] = m_verticalChannelsAngle_SCP128N_v2[i];

    double vA_P = m_verticalChannelsAngle_SCP128P[i]; // 默认使用新的β角
    m_verticalChannelAngle_scp128P_sin_vA_RA[i] = sin(vA_P * m_calRA);
    m_verticalChannelAngle_scp128P_cos_vA_RA[i] = cos(vA_P * m_calRA);
    double vA_N = m_verticalChannelsAngle_SCP128N[i];
    m_verticalChannelAngle_scp128N_sin_vA_RA[i] = sin(vA_N * m_calRA);
    m_verticalChannelAngle_scp128N_cos_vA_RA[i] = cos(vA_N * m_calRA);

    m_verticalChannelsAngle_SCPG_P[i] = m_verticalChannelsAngle_SCPG_P_v1[i];
    m_verticalChannelsAngle_SCPG_N[i] = m_verticalChannelsAngle_SCPG_N_v1[i];

    double vG_P = m_verticalChannelsAngle_SCPG_P[i];
    m_verticalChannelAngle_scpGP_sin_vA_RA[i] = sin(vG_P * m_calRA);
    m_verticalChannelAngle_scpGP_cos_vA_RA[i] = cos(vG_P * m_calRA);
    double vG_N = m_verticalChannelsAngle_SCPG_N[i];
    m_verticalChannelAngle_scpGN_sin_vA_RA[i] = sin(vG_N * m_calRA);
    m_verticalChannelAngle_scpGN_cos_vA_RA[i] = cos(vG_N * m_calRA);
  }

  for (int i = 0; i < 3; i++) {
    m_skewing_sin_scope128[i] = sin(m_skewing_scope128_Angle[i] * m_calRA);
    m_skewing_cos_scope128[i] = cos(m_skewing_scope128_Angle[i] * m_calRA);

    m_skewing_sin_scopeG[i] = sin(m_skewing_scopeG_Angle[i] * m_calRA);
    m_skewing_cos_scopeG[i] = cos(m_skewing_scopeG_Angle[i] * m_calRA);
  }

  m_rotate_scp128P_sin = sin(m_scp128MoveAngleP * m_calRA);
  m_rotate_scp128P_cos = cos(m_scp128MoveAngleP * m_calRA);
  m_rotate_scp128N_sin = sin(m_scp128MoveAngleN * m_calRA);
  m_rotate_scp128N_cos = cos(m_scp128MoveAngleN * m_calRA);

  m_rotate_scpGP_sin = sin(m_scpGMoveAngleP * m_calRA);
  m_rotate_scpGP_cos = cos(m_scpGMoveAngleP * m_calRA);
  m_rotate_scpGN_sin = sin(m_scpGMoveAngleN * m_calRA);
  m_rotate_scpGN_cos = cos(m_scpGMoveAngleN * m_calRA);

  // ScopeX
  for (int i = 0; i < 96; i++) {
    double vA = m_verticalChannelAngle_ScopeX[i]; // β角
    m_verticalChannelAngle_ScopeX_sin_vA_RA[i] = sin(vA * m_calRA);
    m_verticalChannelAngle_ScopeX_cos_vA_RA[i] = cos(vA * m_calRA);
  }

  for (int i = 0; i < 3; i++) {
    m_skewing_sin_scopex[i] = sin(m_skewing_scopex_Angle[i] * m_calRA);
    m_skewing_cos_scopex[i] = cos(m_skewing_scopex_Angle[i] * m_calRA);
  }

  // TempoA3
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_tempoA3[i] = sin(m_tempoA3MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_tempoA3[i] = cos(m_tempoA3MirrorABCAmend[i] * m_calRA);
  }

  // TempoA4
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_tempoA4[i] = sin(m_tempoA4MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_tempoA4[i] = cos(m_tempoA4MirrorABCAmend[i] * m_calRA);
  }

  // FocusB2
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_FocusB2[i] = sin(m_FocusB2MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_FocusB2[i] = cos(m_FocusB2MirrorABCAmend[i] * m_calRA);
  }

  for (int i = 0; i < 64; i++) {
    double vA = m_verticalChannelAngle_FocusB2[i];
    m_verticalChannelAngle_FocusB2_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_FocusB2_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // FocusT
  for (int i = 0; i < 3; i++) {
    m_skewing_sin_FocusT[i] = sin(m_FocusTMirrorABCAmend[i] * m_calRA);
    m_skewing_cos_FocusT[i] = cos(m_FocusTMirrorABCAmend[i] * m_calRA);
  }

  for (int i = 0; i < 96; i++) {
    double vA = m_verticalChannelAngle_FocusT[i];
    m_verticalChannelAngle_FocusT_cos_vA_RA[i] = cos(vA * m_calRA);
    m_verticalChannelAngle_FocusT_sin_vA_RA[i] = sin(vA * m_calRA);
  }

  // LT_Scope128S
  for (int i = 0; i < 32; i++) {
    double vA_P = m_verticalChannelsAngle_SCP128SP[i]; // 默认使用新的β角
    m_verticalChannelAngle_scp128SP_sin_vA_RA[i] = sin(vA_P * m_calRA);
    m_verticalChannelAngle_scp128SP_cos_vA_RA[i] = cos(vA_P * m_calRA);
    double vA_N = m_verticalChannelsAngle_SCP128SN[i];
    m_verticalChannelAngle_scp128SN_sin_vA_RA[i] = sin(vA_N * m_calRA);
    m_verticalChannelAngle_scp128SN_cos_vA_RA[i] = cos(vA_N * m_calRA);
  }

  for (int i = 0; i < 3; i++) {
    m_skewing_sin_scope128S[i] = sin(m_skewing_scope128S_Angle[i] * m_calRA);
    m_skewing_cos_scope128S[i] = cos(m_skewing_scope128S_Angle[i] * m_calRA);
  }

  m_rotate_scp128SP_sin = sin(m_scp128SMoveAngleP * m_calRA);
  m_rotate_scp128SP_cos = cos(m_scp128SMoveAngleP * m_calRA);
  m_rotate_scp128SN_sin = sin(m_scp128SMoveAngleN * m_calRA);
  m_rotate_scp128SN_cos = cos(m_scp128SMoveAngleN * m_calRA);

  // 初始化tw360网口雷达
  if (IsTw360LidarType(_lidarType))
    InitTW360Variables();

  // 串口 S360/S24 与网口 S24 共用角表和诊断名
  if (UsesS360DeviceProfile(_lidarType))
    InitS360Variables();
}

void LidarDevice::InitTW360Variables() {
  // SDK识别到TW360时，将默认FOV设置为0.01-360°
  m_startAngle = 0.01;
  m_endAngle = 360;

  if (_lidarType == LT_TW360_96) {
    m_channelNumber = 96;
    m_laserBlock = 4;
    m_laser_blockSize = m_channelNumber / m_laserBlock;
    for (int i = 0; i < 96; i++) {
      m_verticalChannelAngle_TW360[i] = m_verticalChannelAngle_TW360_96[i];
      double vA = m_verticalChannelAngle_TW360[i];
      m_verticalChannelAngle_TW360_96_cos_vA_RA[i] = cos(vA * m_calRA);
      m_verticalChannelAngle_TW360_96_sin_vA_RA[i] = sin(vA * m_calRA);
    }
  } else {
    for (int i = 0; i < 48; i++) {
      m_verticalChannelAngle_TW360[i] = m_verticalChannelAngle_TW360_50deg[i];
      double vA = m_verticalChannelAngle_TW360[i];
      m_verticalChannelAngle_TW360_cos_vA_RA[i] = cos(vA * m_calRA);

      m_verticalChannelAngle_TW360_sin_vA_RA[i] = sin(vA * m_calRA);
    }
  }

  _lidar_workmodelist = {{0x00, "WORK_MODE"}, {0x02, "FAULT_MODE"}, {0x03, "LOWENERGY_MODE"}, {0x04, "STANDBY_MODE"}, {0x05, "OTA_MODE"}, {0x08, "SELFCHECK_MODE"}};

  // TW360 三角查找表初始化 - 优化性能
  InitTW360TrigLookupTables();
  // TW360 诊断映射表初始化
  InitTW360DiagList();
}

void LidarDevice::InitS360Variables() {
  // SDK识别到S360时，将默认FOV设置为0.01-360°
  m_startAngle = 0.01;
  m_endAngle = 360;

  if (_lidarType == LT_TW360S_16_serialPort_A2) {
    for (int i = 0; i < 16; i++) {
      m_verticalChannelAngle_TW360[i] = m_verticalChannelAngle_S360_A2_16_deg[i];
      double vA = m_verticalChannelAngle_TW360[i];
      m_verticalChannelAngle_TW360S_16_cos_vA_RA[i] = cos(vA * m_calRA);

      m_verticalChannelAngle_TW360S_16_sin_vA_RA[i] = sin(vA * m_calRA);
    }
  } else if (IsS24BProtocol(_lidarType)) {
    ApplyS24BAngleTablesByFov(0);
    _dis_min = 0.1;
    _dis_max = 200.0;
  }

  _lidar_workmodelist = {{0x00, "WORK_MODE"}, {0x02, "FAULT_MODE"}, {0x03, "LOWENERGY_MODE"}, {0x04, "STANDBY_MODE"}, {0x05, "OTA_MODE"}, {0x08, "SELFCHECK_MODE"}};

  // S360 三角查找表初始化 - 优化性能
  InitTW360TrigLookupTables();
  // S360 诊断映射表初始化
  InitS360DiagList();
}

void LidarDevice::InitTW360DiagList() {
  for (int i = 0; i < 64; i++) {
    auto it = DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.find(i);
    if (it != DiagnosticMaps::LIDAR_TYPE_TW360_DIAG_MAP.end()) {
      _diag_namelist[i] = it->second;
      ;
    } else
      _diag_namelist[i] = "";
  }
}

void LidarDevice::InitS360DiagList() {
  for (int i = 0; i < 32; i++) {
    auto it = DiagnosticMaps::LIDAR_TYPE_S360_DIAG_MAP.find(i);
    if (it != DiagnosticMaps::LIDAR_TYPE_S360_DIAG_MAP.end()) {
      // 与 TW360 namelist 对齐：带 [idx] 和等级，供 QueryDiagValue 全量输出
      _diag_namelist[i] =
        DiagnosticMaps::BuildDiagLabel(i, it->second, true);
    } else {
      _diag_namelist[i] = "";
    }
  }
}

// TW360 三角查找表初始化函数
void LidarDevice::InitTW360TrigLookupTables() {
  // 预计算角度查找表，覆盖0-360度，精度0.01度
  for (int i = 0; i < TW360_LOOKUP_TABLE_SIZE; i++) {
    double angle_deg = i * 0.01;            // 角度值，单位度
    double angle_rad = angle_deg * m_calRA; // 转换为弧度

    // 基础三角函数值
    m_TW360_cos_lookup[i] = cos(angle_rad);
    m_TW360_sin_lookup[i] = sin(angle_rad);
  }
}

bool LidarDevice::CreateAndBindSocket() {
  SOCKADDR_IN localAddr;
  localAddr.sin_family = AF_INET;

  // 获取socket 操作的错误码
  auto GetLastSocketError = []() -> int {
#ifdef _WIN32
    return WSAGetLastError();
#else
    return errno;
#endif
  };

  // 绑定端口的lambda函数
  auto bindSocket = [&](int socketType,
                        uint16_t port) -> std::pair<bool, std::string> {
    sockets[socketType] = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sockets[socketType] == INVALID_SOCKET)
      return {false, "Socket is invalid. Failed to create socket."};

    int reuseAddr = 1;
    if (setsockopt(sockets[socketType], SOL_SOCKET, SO_REUSEADDR,
                   reinterpret_cast<const char *>(&reuseAddr),
                   sizeof(reuseAddr))
        == SOCKET_ERROR) {
      // 注意：SO_REUSEADDR 设置失败通常不是致命错误，可以继续执行但记录警告
      std::string warningMsg = "Warning: Failed to set SO_REUSEADDR for port " + std::to_string(port) + " (Error: " + std::to_string(GetLastSocketError()) + ")";

      UnifiedLog("TW_ERR", "[SO_REUSEADDR] " + warningMsg);
    } else {
      UnifiedLog("TW_INFO",
                 "[SO_REUSEADDR] Successfully set SO_REUSEADDR for port " + std::to_string(port));
    }

    localAddr.sin_port = htons(port);
#ifdef __linux__
    localAddr.sin_addr.s_addr = inet_addr(_hostIPOrLidarIPForFilter.data());
#elif _WIN32
    inet_pton(AF_INET, _hostIPOrLidarIPForFilter.data(),
              &(localAddr.sin_addr.s_addr));
#endif
    if (bind(sockets[socketType], (SOCKADDR *)&localAddr, sizeof(localAddr)) == SOCKET_ERROR) {
      std::string errorMsg =
        "Failed to bind port " + std::to_string(port) + " (Error: " + std::to_string(GetLastSocketError()) + ")";
      CloseSocket(socketType);
      return {false, errorMsg};
    }
    return {true, ""};
  };

  // point cloud
  auto [pcfSuccess, pcfError] =
    bindSocket(INPUT_SOCKET_POINT_CLOUD, _pointcloudPort);
  if (!pcfSuccess) {
    _lastBindError = "[PointCloud port] " + pcfError;
    return false;
  }

  // DIF
  auto [difSuccess, difError] = bindSocket(INPUT_SOCKET_DIF, _DIFPort);
  if (!difSuccess) {
    CloseSocket(INPUT_SOCKET_POINT_CLOUD);
    _lastBindError = "[DIF port] " + difError;
    return false;
  }
  // IMU
  if ((_scopeAutoDetect || _lidarType == LT_Duetto || IsTw360LidarType(_lidarType) || _lidarType == LT_TW360S_16_serialPort_A2 || _lidarType == LT_TW360S_24_serialPort_B || _lidarType == LT_TW360S_24_ETH || _lidarType == LT_Scope128 || _lidarType == LT_Scope_G) && _IMUPort != _DIFPort) {
    auto [imuSuccess, imuError] = bindSocket(INPUT_SOCKET_IMU, _IMUPort);
    if (!imuSuccess) {
      CloseAllSockets();
      _lastBindError = "[IMU port] " + imuError;
      return false;
    }

  } else {
    sockets[INPUT_SOCKET_IMU] = INVALID_SOCKET;
  }
  return true;
}

void LidarDevice::CloseSocket(int socketType) {
  if (sockets[socketType] != INVALID_SOCKET) {
#ifdef __linux__
    close(sockets[socketType]);
#elif _WIN32
    closesocket(sockets[socketType]);
#endif
    sockets[socketType] = INVALID_SOCKET;
  }
}

void LidarDevice::CloseAllSockets() {
  for (int i = 0; i < N_INPUT_SOCKETS; i++) {
    CloseSocket(i);
  }
}

void LidarDevice::ReadFromNetworkThread() {
  int bind_times = 0;
  while (true) {
    if (!CreateAndBindSocket()) {
      if (bind_times >= 5) {
        ReportException(Exception(ERR_INIT_SOCKET,
                                  std::string("Create or bind socket error, retry bind ") + std::to_string(bind_times) + std::string(" times failed! Last error: " + _lastBindError)));
        return;
      }

      std::this_thread::sleep_for(std::chrono::seconds(2));
      ReportException(Exception(TIPS_TIMEOUT_POINT,
                                std::string("Create or bind socket error, retry bind ") + std::to_string(++bind_times) + std::string(" times! Last error: " + _lastBindError)));
    } else
      break;
  }

  SOCKADDR_IN sendAddr, recvAddr;
  socklen_t nRecvAddrSize = sizeof(recvAddr);

#ifdef __linux__
  sendAddr.sin_addr.s_addr = inet_addr(_lidarIPOrPcapPath.data());
#elif _WIN32
  inet_pton(AF_INET, _lidarIPOrPcapPath.data(), &(sendAddr.sin_addr.s_addr));
#endif

  _packageList.Clear();

  while (_run) {
    fd_set readfds;
    FD_ZERO(&readfds);
    int max_fd = 0;
    // 遍历所有套接字，筛选有效描述符并计算最大值
    for (int i = 0; i < N_INPUT_SOCKETS; i++) {
      if (sockets[i] != INVALID_SOCKET) { // 跳过无效套接字
        FD_SET(sockets[i], &readfds);
        if (sockets[i] > max_fd) {
          max_fd = sockets[i];
        }
      }
    }

    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;

    int ret = select(max_fd + 1, &readfds, NULL, NULL, &tv);

    if (ret < 0) {
      HandleSocketError("select error", ERR_SELECT_SOCKET);
      break;
    }

    if (ret == 0) {
      // time out
      ReportException(Exception(TIPS_TIMEOUT_SELECT, std::string("select time out ")));
      continue;
    }
    // 处理点云数据
    if (FD_ISSET(sockets[INPUT_SOCKET_POINT_CLOUD], &readfds)) {
      HandleSocketData(INPUT_SOCKET_POINT_CLOUD, recvAddr, nRecvAddrSize,
                       sendAddr, ERR_SOCKET_RECV_POINT, "point cloud data");
      // 标记是否有PCF数据接收
      if (_isWaitingPCF.load()) // 如果正在等待PCF数据
      {
        std::lock_guard<std::mutex> lock(_pcfMutex);
        _pcfDataReceived.store(true);
        _pcfCV.notify_all();
        if (_pcfCallback)
          _pcfCallback(true);
      }
    }
    // 处理DIF数据
    if (FD_ISSET(sockets[INPUT_SOCKET_DIF], &readfds)) {
      HandleSocketData(INPUT_SOCKET_DIF, recvAddr, nRecvAddrSize, sendAddr,
                       ERR_SOCKET_RECV_DIF, "DIF data");
    }

    // 处理IMU数据
    if (sockets[INPUT_SOCKET_IMU] != INVALID_SOCKET && FD_ISSET(sockets[INPUT_SOCKET_IMU], &readfds)) {
      HandleSocketData(INPUT_SOCKET_IMU, recvAddr, nRecvAddrSize, sendAddr,
                       ERR_SOCKET_RECV_IMU, "IMU data");
    }
  }

  // 安全关闭所有套接字
  CloseAllSockets();
}
void LidarDevice::HandleSocketData(int socketType, SOCKADDR_IN &recvAddr,
                                   socklen_t &addrSize,
                                   const SOCKADDR_IN &sendAddr,
                                   ErrorCode errorCode, const char *desc) {
  UDPPackage::Ptr udpData = _packageList.PopFreePackage();
  if (!udpData)
    udpData = _packageList.PopPackage();

  udpData->m_length =
    recvfrom(sockets[socketType], udpData->m_szData, UDP_MAX_LENGTH, 0,
             (SOCKADDR *)&recvAddr, &addrSize);

  if (udpData->m_length < 0) {
    _packageList.PushFreePackage(udpData);
    HandleSocketError(std::string("recv ") + desc + " failed err", errorCode);
    return;
  }

  if (sendAddr.sin_addr.s_addr == recvAddr.sin_addr.s_addr && IsValidFrame(udpData->m_szData, udpData->m_length)) {
    CalNowTime(udpData);
    if (_enableUdpRecording) {
      // 非阻塞放入队列.生产者
      _recordQueue.PushRecordPackage(udpData);
    }
    // 自动识别组的 DIF 延后到 DecodeImp，避免 ROS 原始包回调绕过识别。
    if (_is_useUdpROSmsg && _lidarObserver && !(_scopeAutoDetect && udpData->m_length == 1024)) {
#ifdef __linux__
      _lidarObserver->OnRawPacket(udpData);
#endif
    }
    _packageList.PushPackage(udpData);
  } else {
    _packageList.PushFreePackage(udpData);
  }
}

void LidarDevice::HandleSocketError(const std::string &msg,
                                    ErrorCode errorCode) {
#ifdef __linux__
  int err = errno;
#elif _WIN32
  int err = GetLastError();
#endif
  ReportException(Exception(errorCode, msg + " " + std::to_string(err)));
}
void LidarDevice::ReadFromLocalThread() {
#ifdef __linux__
  DIR *dir;
  struct dirent *entry;
  std::vector<std::string> pcapFolder;

  if ((dir = opendir(_lidarIPOrPcapPath.c_str())) == NULL) {
    pcapFolder.push_back(_lidarIPOrPcapPath);
  } else {
    while ((entry = readdir(dir)) != NULL) {
      std::string fileName = entry->d_name;
      const std::string suffix = "pcap";
      if (fileName.length() > suffix.length() && (0 == fileName.compare(fileName.length() - suffix.length(), suffix.length(), suffix))) {
        pcapFolder.push_back(_lidarIPOrPcapPath + '/' + fileName);
      }
    }
    std::sort(pcapFolder.begin(), pcapFolder.end());
  }

  closedir(dir);

  int pcap_num = pcapFolder.size();
  int pcap_idx = 0;
  while (_run) {
    std::ifstream inStream(pcapFolder[pcap_idx],
                           std::ios_base::in | std::ios_base::binary);
    if (!inStream) {
      ReportException(Exception(ERR_OPEN_PCAP_FAILED,
                                "Open pcap file failed!" + pcapFolder[pcap_idx]));
      return;
    }
    inStream.seekg(sizeof(Pcap_FileHeader), std::ios::beg);
    if (inStream.eof()) {
      ReportException(Exception(ERR_PCAP_FILE_INVALID, "The pcap file is invalid!"));
      return;
    }

    _curIndex = 1;
    while (_run) {
      if (!_seeking) {
        uint64_t index = _frameIndex.exchange(0);
        if (index) {
          while (!_callbackdone && _run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
          }
          if (!_run)
            break;
          inStream.seekg(_seekPointCloud[index - 1], std::ios::beg);
          _seeking.store(true);
          _curIndex = index;
          _packageList.Clear();
          _pointCloudPtr->clear();
          _last_tv_sec = 0;
          _last_tv_usec = 0;
        } else if (!_play) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          _last_tv_sec = 0;
          _last_tv_usec = 0;
          continue;
        }
      }

      UDPPackage::Ptr udpData = _packageList.PopFreePackage();

      if (!udpData) {
        udpData = _packageList.PopPackage();
        udpData->frameIndex = 0;
        udpData->framed = false;
      }

      if (_parsed) {
        if (_seeking) {
          if (inStream.tellg() == _seekPointCloud[_curIndex]) {
            _seeking.store(false);
            udpData->framed = true;
            _callbackdone = false;
          }
        } else {
          if (_curIndex < _seekPointCloud.size() - 1 && inStream.tellg() == _seekPointCloud[_curIndex + 1]) {
            udpData->framed = true;
            _curIndex++;
          }
        }
      }

      if (!ReadUdpPacket(inStream, udpData, _seeking)) {
        _callbackdone.store(true);
        _seeking.store(false);
        break;
      }

      CalNowTime(udpData);
      udpData->frameIndex = _curIndex;
      if (_is_useUdpROSmsg && _lidarObserver && !(_scopeAutoDetect && udpData->m_length == 1024)) {
#ifdef __linux__
        _lidarObserver->OnRawPacket(udpData);
#endif
      }
      _packageList.PushPackage(udpData);
    }

    ReportException(Exception(TIPS_REPEAT_PLAY,
                              "end of pcap file:" + pcapFolder[pcap_idx]));

    inStream.clear();
    ResetStateAfterPlayPcap();

    pcap_idx++;
    if (pcap_idx == pcap_num) {
      pcap_idx = 0;
      _play.store(_repeat);
      if (_repeat) {
        ReportException(Exception(TIPS_REPEAT_PLAY,
                                  "end of all pcap file, start repeat! \n"));
      } else {
        ReportException(Exception(TIPS_REPEAT_PLAY,
                                  "end of all pcap file, stop read pcap! \n"));
      }
    }
  }

#elif _WIN32
  std::ifstream inStream(_lidarIPOrPcapPath,
                         std::ios_base::in | std::ios_base::binary);
  if (!inStream) {
    ReportException(Exception(ERR_OPEN_PCAP_FAILED, "Open pcap file failed!"));
    return;
  }

  while (_run) {
    inStream.seekg(sizeof(Pcap_FileHeader), std::ios::beg);
    if (inStream.eof()) {
      ReportException(Exception(ERR_PCAP_FILE_INVALID, "The pcap file is invalid!"));
      return;
    }

    _curIndex = 1;
    while (_run) {
      if (!_seeking) {
        uint64_t index = _frameIndex.exchange(0);
        if (index) {
          while (!_callbackdone && _run) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
          }
          if (!_run)
            break;
          inStream.seekg(_seekPointCloud[index - 1], std::ios::beg);
          _seeking.store(true);
          _curIndex = index;
          _packageList.Clear();
          _pointCloudPtr->clear();
          _last_tv_sec = 0;
          _last_tv_usec = 0;
        } else if (!_play) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
          _last_tv_sec = 0;
          _last_tv_usec = 0;
          continue;
        }
      }

      UDPPackage::Ptr udpData = _packageList.PopFreePackage();

      if (!udpData) {
        udpData = _packageList.PopPackage();
        udpData->frameIndex = 0;
        udpData->framed = false;
      }

      if (_parsed) {
        if (_seeking) {
          if (inStream.tellg() == _seekPointCloud[_curIndex]) {
            _seeking.store(false);
            udpData->framed = true;
            _callbackdone = false;
          }
        } else {
          if (_curIndex < _seekPointCloud.size() - 1 && inStream.tellg() == _seekPointCloud[_curIndex + 1]) {
            udpData->framed = true;
            _curIndex++;
            // UnifiedLog("TW_INFO", "_curIndex:" + std::to_string(_curIndex));
          }
        }
      }

      if (!ReadUdpPacket(inStream, udpData, _seeking)) {
        UnifiedLog("TW_ERR", "Not valide udp pcaket.");
        _callbackdone.store(true);
        _seeking.store(false);
        break;
      }
      CalNowTime(udpData);
      udpData->frameIndex = _curIndex;
      _packageList.PushPackage(udpData);
    }

    ReportException(Exception(TIPS_REPEAT_PLAY, "end of pcap file, repeat play data! \n"));

    inStream.clear();
    ResetStateAfterPlayPcap();
    _play.store(_repeat);
  }

#endif
}

void LidarDevice::DecodeThread() {
  while (_run) {
    if (_serialOutputProtocol == SerialOutputProtocol::Mixed && _serialMixedPipelineReady) {
      SerialMixedFrameBuffer::ReadyFrameView ready{};
      if (!_mixedFrameBuffer.WaitReadyFrame(ready, 0)) {
        continue;
      }
      // 切帧以合并器为准：最后一个有效槽是帧尾，残帧也在此处出点云。
      // 网口 S24 不进这条路径，仍由包号/周期计数切帧。
      auto decodable = [this](const SerialMixedFrameBuffer::Slot &slot) {
        if (!slot.filled) {
          return false;
        }
        return _lidarType == LT_TW360S_16_serialPort_A2
                 ? (slot.len == 72 || slot.len == 120)
                 : (slot.len == 96 || slot.len == 168);
      };
      uint32_t end = ready.packets_per_frame;
      while (end > 0 && !decodable(ready.slots[end - 1])) {
        --end;
      }
      UDPPackage::Ptr pkg;
      if (end > 0) {
        pkg = _packageList.PopFreePackage();
      }
      if (pkg) {
        for (uint32_t slot_i = 0; slot_i < end; ++slot_i) {
          const auto &slot = ready.slots[slot_i];
          if (!decodable(slot)) {
            continue;
          }
          memcpy(pkg->m_szData, slot.payload, slot.len);
          pkg->m_length = static_cast<int>(slot.len);
          CalNowTime(pkg);
          const bool isLast = (slot_i + 1 == end);
          pkg->frameIndex = ready.frame_no;
          pkg->framed = isLast;
          if (_enableUdpRecording) {
            auto recorded = std::make_shared<UDPPackage>();
            memcpy(recorded->m_szData, slot.payload, slot.len);
            recorded->m_length = pkg->m_length;
            recorded->t_sec = pkg->t_sec;
            recorded->t_usec = pkg->t_usec;
            recorded->frameIndex = ready.frame_no;
            recorded->framed = isLast;
            _recordQueue.PushRecordPackage(recorded);
          }
          DecodeImp(pkg);
        }
        _packageList.PushFreePackage(pkg);
      }
      _mixedFrameBuffer.ReleaseFrame(ready.buffer_index);
      continue;
    }

    if (_packageList.Size() <= 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
      continue;
    }

    UDPPackage::Ptr packagePtr = _packageList.PopPackage();

    if (!packagePtr)
      continue;

    // 保留之前丢弃pkglen=120的逻辑，增加判断防止S36016线双回波的包被误杀
    if (_lidarType != LT_TW360S_16_serialPort_A2) {
      if (packagePtr->m_length == 120) {
        _packageList.PushFreePackage(packagePtr);
        continue;
      }
    }
    DecodeImp(packagePtr);
    _packageList.PushFreePackage(packagePtr);
  }
}

void LidarDevice::ParsePcapThread() {
  _seekPointCloud.clear();
  _seekPointCloud.reserve(1000);
  _pointCloudPtr = make_shared_point_cloud;
  _pointCloudPtr->reserve(10000);
  uint64_t totalSize;
  std::ifstream inStream(_lidarIPOrPcapPath,
                         std::ios_base::in | std::ios_base::binary);

  inStream.seekg(0, std::ios::end);
  totalSize = inStream.tellg();
  inStream.seekg(sizeof(Pcap_FileHeader), std::ios::beg);
  UDPPackage::Ptr udpData(new UDPPackage);
  float maxAngel;
  _last_tv_sec = 0;
  _last_tv_usec = 0;
  int frameIndex = 0;
  while (ReadUdpPacket(inStream, udpData, true)) {
    // 保留之前丢弃pkglen=120的逻辑，增加判断防止S36016线双回波的包被误杀
    if (_lidarType != LT_TW360S_16_serialPort_A2) {
      if (udpData->m_length == 120) {
        continue;
      }
    }
    bool exception = false;
    if (DecodeImp(udpData, &maxAngel, &exception)) {
      _seekPointCloud.push_back((uint64_t)inStream.tellg());
      _lidarObserver->OnParsePcapProcess(
        _lidarInfo, (float)inStream.tellg() * 100 / totalSize, frameIndex++,
        _stamp);
    }

    if (exception) {
      _parsed = false;
      std::lock_guard<std::mutex> lock(_mutex);
      _parsing.store(false);
      _status = LD_STOPED;
      return;
    }
  }

  _parsed.store(_parsing);
  _lidarObserver->OnParsePcapProcess(_lidarInfo, _parsed ? 100 : 0, 0, _stamp);
  std::lock_guard<std::mutex> lock(_mutex);
  _parsing.store(false);
  _status = LD_STOPED;
}
void LidarDevice::RecordThread() {
  const size_t MAX_PACKET_SIZE = 100; // 每次最多从队列中取出100个，写入文件中
  std::vector<UDPPackage::Ptr> batchPackets;
  // std::vector<SerialPackage::Ptr> serialBatch;
  batchPackets.reserve(MAX_PACKET_SIZE);
  // serialBatch.reserve(MAX_PACKET_SIZE);

  while (_recordRunning) {
    batchPackets.clear();
    // serialBatch.clear();
    if (_recordQueue.TryDequeuePackage(batchPackets, MAX_PACKET_SIZE)) {
      // 批量写入文件
      std::lock_guard<std::mutex> lock(_fileMutex);
      for (auto &pkt : batchPackets) {
        WritePacketToFile(pkt);
      }
      _recordFile.flush();
    }
    // if (_recordQueueSerial.TryDequeuePackage(serialBatch, MAX_PACKET_SIZE)) {
    //   // 批量写入文件
    //   std::lock_guard<std::mutex> lock(_fileMutex);
    //   for (auto &pkt : serialBatch) {
    //     WritePacketToFile(pkt);
    //   }
    //   _recordFile.flush();
    // }

    else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}
bool LidarDevice::ReadUdpPacket(std::ifstream &inStream,
                                UDPPackage::Ptr &udpData, bool fast) {
  while (true) {
    if (!_parsing && !_run) {
      std::lock_guard<std::mutex> lock(_mutex);
      _status = LD_STOPED;
      return false;
    }

    // pcap pack
    Pcap_PktHdr pcap_pkt_hdr;
    std::streamsize readSize =
      inStream.read((char *)(&pcap_pkt_hdr), sizeof(Pcap_PktHdr)).gcount();

    if (pcap_pkt_hdr.len > UDP_MAX_LENGTH) {
      if (SeekNextValidPacketOffset(inStream))
        continue;
      else
        break;
    }

    if (readSize != sizeof(Pcap_PktHdr))
      break;

    // net pack
    NETHdr net_hdr;
    readSize = inStream.read((char *)(&net_hdr), sizeof(NETHdr)).gcount();

    if (readSize != sizeof(NETHdr))
      break;
    // check invalid
    if (0x0008 != net_hdr.net_type) {
      // ignore
      inStream.seekg(pcap_pkt_hdr.len - sizeof(NETHdr), std::ios::cur);
      continue;
    }

    // IP pcak
    IPHdr ip_hdr;
    readSize = inStream.read((char *)(&ip_hdr), sizeof(IPHdr)).gcount();

    if (readSize != sizeof(IPHdr))
      break;
    // check invalid
    if (_hostIPOrLidarIPForFilter != ip_hdr.GetSourceIP() || ip_hdr.protocol != 17) {
      // ignore
      inStream.seekg(pcap_pkt_hdr.len - sizeof(NETHdr) - sizeof(IPHdr),
                     std::ios::cur);

      continue;
    }

    // UDP pack
    UDPHdr udp_hdr;
    readSize = inStream.read((char *)(&udp_hdr), sizeof(UDPHdr)).gcount();

    if (readSize != sizeof(UDPHdr))
      break;
    // check invalid
    // 检查是否是点云数据端口
    bool isPointCloudData = (_pointcloudPort == udp_hdr.GetDestPort() || 10110 == udp_hdr.GetDestPort());

    // 检查是否是我们需要处理的端口（任何一种）
    bool isValidPort = (isPointCloudData || _DIFPort == udp_hdr.GetDestPort() || _IMUPort == udp_hdr.GetDestPort());

    if (!isValidPort) {
      // ignore

      inStream.seekg(pcap_pkt_hdr.len - sizeof(NETHdr) - sizeof(IPHdr) - sizeof(UDPHdr),
                     std::ios::cur);
      continue;
    }

    if (!fast && isPointCloudData) {
      if (0 == _last_tv_sec && 0 == _last_tv_usec) {
        _last_tv_sec = pcap_pkt_hdr.tv_sec;
        _last_tv_usec = pcap_pkt_hdr.tv_usec;
        _beginPlayTime = std::chrono::system_clock::now();

      } else {
        long long diff_usecond = 0;
        if (pcap_pkt_hdr.tv_sec == _last_tv_sec) {
          if (pcap_pkt_hdr.tv_usec <= _last_tv_usec)
            diff_usecond = 0;
          else
            diff_usecond = (long long)(pcap_pkt_hdr.tv_usec) - _last_tv_usec;
        } else if (pcap_pkt_hdr.tv_sec > _last_tv_sec) {
          diff_usecond = (pcap_pkt_hdr.tv_sec - _last_tv_sec - 1) * 1000000 + (1000000 - _last_tv_usec) + pcap_pkt_hdr.tv_usec;
        } else {
          diff_usecond = 0;
        }

        _last_tv_sec = pcap_pkt_hdr.tv_sec;
        _last_tv_usec = pcap_pkt_hdr.tv_usec;

        _beginPlayTime += std::chrono::microseconds(int(diff_usecond / _rate));

        std::this_thread::sleep_until(_beginPlayTime);
      }
    }

    // data pack
    udpData->m_length = udp_hdr.GetLength() - sizeof(UDPHdr);

    if (udpData->m_length > UDP_MAX_LENGTH - sizeof(NETHdr) - sizeof(IPHdr) - sizeof(UDPHdr)) {
      if (SeekNextValidPacketOffset(inStream))
        continue;
      else
        break;
    }

    udpData->t_sec = pcap_pkt_hdr.tv_sec;
    udpData->t_usec = pcap_pkt_hdr.tv_usec;
    readSize = inStream.read(udpData->m_szData, udpData->m_length).gcount();

    if (readSize != udpData->m_length)
      break;

    if (!IsValidFrame(udpData->m_szData, udpData->m_length)) {
      if (SeekNextValidPacketOffset(inStream))
        continue;
      else
        break;
    }

    return true;
  }

  return false;
}

bool LidarDevice::DecodeImp(const UDPPackage::Ptr &udpData, float *maxAngle,
                            bool *exception) {
  bool ret = false;
  start_time = std::chrono::high_resolution_clock::now();
  if (_scopeAutoDetect) {
    // 型号识别必须早于 DIF 解析和点云分发：两种型号都有 1212 字节包。
    if (udpData->m_length == 1024) {
      if (!IsValidFrame(udpData->m_szData, udpData->m_length)) {
        ON_DECODE_EXCEPTION
        return false;
      }
      const char *data = udpData->m_szData;
      const unsigned int deviceType = static_cast<unsigned char>(data[11]);
      // std::cout << "deviceType: " << deviceType << std::endl; 
      if ((deviceType != 8 && deviceType != 27) ||
          (_scopeDeviceType != -1 && deviceType != static_cast<unsigned int>(_scopeDeviceType))) {
        ON_DECODE_EXCEPTION
        return false;
      }
      if (_scopeDeviceType == -1) {
        _scopeDeviceType = static_cast<int>(deviceType);
        // deviceType=8 时按 PS 版本字符串分流，与旧版一致：
        // 仅 "7.0.x"（首字符为 7 且第三字符为 0）→ Scope128S，其余 → Scope128。
        // deviceType=27 → ScopeX2（极目8.0）。
        char psVersion[16] = {'\0'};
        snprintf(psVersion, sizeof(psVersion), "%d.%d.%d", data[17], data[18], data[19]);
        _lidarType = deviceType == 27 ? LT_ScopeX
                     : (psVersion[0] == '7' && psVersion[2] == '0')
                         ? LT_Scope128S
                         : LT_Scope128;
        _lidarInfo.lidarType = _lidarType;
        {
          std::ostringstream oss;
          oss << "parsed lidar type: "
              << LidarTypeToStr(static_cast<int>(_lidarType))
              << " (" << static_cast<int>(_lidarType)
              << "), PS " << psVersion;
          UnifiedLog("TW_INFO", oss.str());
        }
        _lidarTypeFromDIF = _scopeDeviceType;
      }
    } else if (_scopeDeviceType == -1) {
      // 不阻塞接收线程，也不把识别前的点云混入首个有效帧。
      return false;
    }
  }
  switch (_lidarType) {
  case LT_Tensor16:
    if (udpData->m_length == 1440)
      ret = DecodeTensor16(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_Tensor32:
    if (udpData->m_length == 1440)
      ret = DecodeTensor32(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope192:
    if (udpData->m_length == 1120)
      ret = DecodeScope192(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_Duetto:
    if (udpData->m_length == 1348)
      ret = DecodeDuetto(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Duetto(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 128)
      DecodeIMUData(udpData->m_szData);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_TempoA1:
    if (udpData->m_length == 1120)
      ret = DecodeTempoA1(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_ScopeMini:
  case LT_TempoA2:
    if (udpData->m_length == 1120)
      ret = DecodeTempoA2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_TempoA3:
    if (udpData->m_length == 1120)
      ret = DecodeTempoA3(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_TempoA4:
    if (udpData->m_length == 1348)
      ret = DecodeTempoA4(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeTempoA4Calib(udpData->m_szData, &udpData->t_sec,
                               &udpData->t_usec, maxAngle, udpData->frameIndex,
                               udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_TempoA4(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Tensor48:
    if (udpData->m_length == 1348)
      ret = DecodeTensor48(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeTensor48Calib(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Tensor48(udpData->m_szData);
      if (_lidarTypeFromDIF != 1)
        ON_DECODE_EXCEPTION
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Tensor48_Depth:
    if (udpData->m_length == 964)
      ret = DecodeTensor48Depth(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope256:
  case LT_Scope256_SmallBlind:
    m_decode_for_scope128H = false;
    if (udpData->m_length == 1348)
      ret = DecodeScope256(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope256(udpData->m_szData);
      if (_lidarTypeFromDIF != 2)
        ON_DECODE_EXCEPTION
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope128H:
    m_decode_for_scope128H = true;
    if (udpData->m_length == 1348)
      ret = DecodeScope256(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope256(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope256_Depth:
    if (udpData->m_length == 964)
      ret = DecodeScope256Depth(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else
      ON_DECODE_EXCEPTION
    break;
  case LT_FocusB1:
    _isLidarReady = true;
    if (udpData->m_length == 1120)
      ret = DecodeFocusB1(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_FocusB1(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_FocusB2_B3_MP:
    if (udpData->m_length == 1120) {
      _isLidarReady =
        true; // 因为Focus_MP默认不传DIF帧，所以需要将该参数置为true，不影响正常回调
      ret = DecodeTempoA2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1348)
      ret = DecodeFocusB2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeFocusB2Calib(udpData->m_szData, &udpData->t_sec,
                               &udpData->t_usec, maxAngle, udpData->frameIndex,
                               udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_FocusB2(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_FocusB2_64:
    if (udpData->m_length == 1212) {
      ret =
        DecodeFocusB2_64(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1024) {
      DecodeDIFData_FocusB2(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_FocusT:
    if (udpData->m_length == 1020) { // 双回波
      ret = DecodeFocusT(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1236) // 单回波
      ret = DecodeFocusT_2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212) // 标定
      ret = DecodeFocusTCalib(udpData->m_szData, &udpData->t_sec,
                              &udpData->t_usec, maxAngle, udpData->frameIndex,
                              udpData->framed);
    else if (udpData->m_length == 1024) { // DIF
      DecodeDIFData_FocusT(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_C2503:
  case LT_Scope128:
    if (udpData->m_length == 1348)
      ret = DecodeScope128(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1236)
      ret =
        DecodeScope128_2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeScope128Calib(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope128(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      // if (_lidarTypeFromDIF != 8)
      //   ON_DECODE_EXCEPTION
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 50) {
      DecodeIMUData_Scope_G(udpData->m_szData, &udpData->t_sec,
                            &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope_G:
    if (udpData->m_length == 1348)
      ret = DecodeScope128(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1236)
      ret =
        DecodeScope128_2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeScope_G_Calib(udpData->m_szData, &udpData->t_sec,
                                &udpData->t_usec, maxAngle, udpData->frameIndex,
                                udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope128(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 50) {
      DecodeIMUData_Scope_G(udpData->m_szData, &udpData->t_sec,
                            &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope128F:
    if (udpData->m_length == 1348)
      ret = DecodeScope128F(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                        maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeScope128FCalib(udpData->m_szData, &udpData->t_sec,
                                 &udpData->t_usec, maxAngle,
                                 udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope256(udpData->m_szData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_TW360:
    if (udpData->m_length == 1348) {
      _curPacketLength = udpData->m_length;
      ret = DecodeTW360(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                        maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1016) {
      _curPacketLength = udpData->m_length;
      ret = DecodeTW360_2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                          maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1212) {
      _curPacketLength = udpData->m_length;
      ret = DecodeTW360Calib(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1008) {
      _isLidarReady = true;
      ret = DecodeTW360Debug(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                         maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1024) {
      DecodeDIFData_TW360(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 36) {
      DecodeIMUData_TW360(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_TW360_96:
    if (udpData->m_length == 812) {
      _curPacketLength = udpData->m_length;
      ret = DecodeTW360_96(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                           maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1024) {
      DecodeDIFData_TW360(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 36) {
      DecodeIMUData_TW360(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_ScopeX:
    if (udpData->m_length == 812){
      ret = DecodeScopeX(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                  maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1212) {
      ret = DecodeScopeX_2(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                  maxAngle, udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 1024) {
      DecodeDIFData_ScopeX(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 50) {
      DecodeIMUData_Scope_G(udpData->m_szData, &udpData->t_sec,
                            &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_Scope128S:
    if (udpData->m_length == 1348)
      ret = DecodeScope128S(udpData->m_szData, &udpData->t_sec, &udpData->t_usec,
                        maxAngle, udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1236)
      ret = DecodeScope128S_2(udpData->m_szData, &udpData->t_sec,
                              &udpData->t_usec, maxAngle, udpData->frameIndex,
                              udpData->framed);
    else if (udpData->m_length == 1212)
      ret = DecodeScope128SCalib(udpData->m_szData, &udpData->t_sec,
                                 &udpData->t_usec, maxAngle,
                                 udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 1024) {
      DecodeDIFData_Scope128S(udpData->m_szData, &udpData->t_sec, &udpData->t_usec);
      if (_lidarTypeFromDIF != 8)
        ON_DECODE_EXCEPTION
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else
      ON_DECODE_EXCEPTION
    break;
  case LT_TW360S_16_serialPort_A2: // 16线串口
    // std::cout << "LT_TW360S_16_serialPort_A2:" << udpData->m_length << std::endl;
    if (udpData->m_length == 72) {
      ret = DecodeTW360S_16_serialport_A2(udpData->m_szData, &udpData->t_sec,
                                          &udpData->t_usec, maxAngle,
                                          udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 120) {
      ret = DecodeTW360S_16_serialport_A2_2(udpData->m_szData, &udpData->t_sec,
                                            &udpData->t_usec, maxAngle,
                                            udpData->frameIndex, udpData->framed);
    } else if (udpData->m_length == 106) {
      DecodeDIFData_TW360S_16_serialport(udpData->m_szData, &udpData->t_sec,
                                         &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 34) {
      Decode_serialport_IMU(udpData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else {
      ON_DECODE_EXCEPTION
    }
    break;
  case LT_TW360S_24_ETH:          // 网口 S24，帧布局与串口 S24B 相同
  case LT_TW360S_24_serialPort_B: // 24线串口
    if (udpData->m_length == 96)
      ret = DecodeTW360S_24_serialport_B(udpData->m_szData, &udpData->t_sec,
                                         &udpData->t_usec, maxAngle,
                                         udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == 168)
      ret = DecodeTW360S_24_serialport_B_2(udpData->m_szData, &udpData->t_sec,
                                           &udpData->t_usec, maxAngle,
                                           udpData->frameIndex, udpData->framed);
    else if (udpData->m_length == SERIAL_DIF_FRAME_SIZE ||
             (_lidarType == LT_TW360S_24_ETH &&
              udpData->m_length == S24_ETH_DIF_FRAME_SIZE)) {
      DecodeDIFData_TW360S_24_serialport(udpData->m_szData, udpData->m_length, &udpData->t_sec,
                                         &udpData->t_usec);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else if (udpData->m_length == 34) {
      Decode_serialport_IMU(udpData);
      PointCloudCallback(udpData->framed, udpData->frameIndex);
    } else ON_DECODE_EXCEPTION
    break;
  default:
    ON_DECODE_EXCEPTION
    break;
  }

  // 型号识别完成后向 ROS 透传原始 DIF；PCAP 预扫描不产生原始包回调。
#ifdef __linux__
  if (_scopeAutoDetect && udpData->m_length == 1024 &&
      !maxAngle && _is_useUdpROSmsg && _lidarObserver) {
    _lidarObserver->OnRawPacket(udpData);
  }
#endif
  return ret;
}

//--------------------------------------------------------------------------------------

bool LidarDevice::isValidSerialPort(const std::string &path) {
#ifdef _WIN32
  return std::regex_match(path,
                          std::regex("COM\\d+", std::regex_constants::icase));
#else
  return !path.empty() && path.find("/dev/tty") == 0;
#endif
}
bool LidarDevice::OpenSerialPort() {
#ifdef _WIN32

  std::string targetPort = _serialPortPath;

  // 如果路径里还没加过前缀，则自动补全
  if (targetPort.find("\\\\.\\") == std::string::npos) {
    targetPort = "\\\\.\\" + targetPort;
  }

  _hSerial = CreateFileA(targetPort.c_str(), GENERIC_READ | GENERIC_WRITE,
                         0, // 独占访问
                         NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
  if (_hSerial == INVALID_HANDLE_VALUE) {
    return false;
  }

  if (!SetupComm(_hSerial, 1024 * 1024, 1024 * 1024)) { // 1MB 接收/发送缓冲区
    std::cerr << "SetupComm failed: " << GetLastError() << std::endl;
    CloseHandle(_hSerial);
    return false;
  }

  DCB dcbSerialParams = {0};
  dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
  if (!GetCommState(_hSerial, &dcbSerialParams)) {
    CloseHandle(_hSerial);
    _hSerial = INVALID_HANDLE_VALUE;
    return false;
  }

  dcbSerialParams.BaudRate = _serialBaudRate; // 8 Mbps
  dcbSerialParams.ByteSize = 8;
  dcbSerialParams.StopBits = ONESTOPBIT;
  dcbSerialParams.Parity = NOPARITY;

  if (!SetCommState(_hSerial, &dcbSerialParams)) {
    CloseHandle(_hSerial);
    _hSerial = INVALID_HANDLE_VALUE;
    return false;
  }

  COMMTIMEOUTS timeouts = {0};
  timeouts.ReadIntervalTimeout = 1;
  timeouts.ReadTotalTimeoutConstant = 1;
  timeouts.ReadTotalTimeoutMultiplier = 1;
  SetCommTimeouts(_hSerial, &timeouts);

#else
  // Linux 部分：使用 termios2 配置自定义波特率
  _serialFd = open(_serialPortPath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (_serialFd < 0) {
    perror("Open Serial Failed");
    std::cerr << "Try: sudo usermod -a -G dialout $USER and re-login"
              << std::endl;
    return false;
  }

  struct termios2 tio2;
  if (ioctl(_serialFd, TCGETS2, &tio2) != 0) {
    perror("TCGETS2");
    close(_serialFd);
    return false;
  }

  // 设置原始模式（cfmakeraw 等效）
  tio2.c_iflag &=
    ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
  tio2.c_oflag &= ~OPOST;
  tio2.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
  tio2.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
  tio2.c_cflag |= CS8 | CLOCAL | CREAD;

  // 超时设置（与原始代码一致：非阻塞模式，0.1秒超时）
  tio2.c_cc[VMIN] = 0;
  tio2.c_cc[VTIME] = 1; // 0.1 秒

  // 启用自定义波特率
  tio2.c_cflag &= ~CBAUD;
  tio2.c_cflag |= BOTHER;          // 使用自定义速率
  tio2.c_ispeed = _serialBaudRate; // 输入波特率
  tio2.c_ospeed = _serialBaudRate; // 输出波特率

  if (ioctl(_serialFd, TCSETS2, &tio2) != 0) {
    perror("TCSETS2");
    close(_serialFd);
    return false;
  }

  // 清空缓冲区
  if (ioctl(_serialFd, TCFLSH, TCIOFLUSH) != 0) {
    perror("TCFLSH");
    // 非致命，继续执行
  }

  return true;
#endif
  return true;
}

int LidarDevice::ReadFromSerial(unsigned char *buf, int len) {
  if (len <= 0)
    return -1;

#ifdef _WIN32
  DWORD bytesRead = 0;
  if (!ReadFile(_hSerial, buf, len, &bytesRead, NULL)) {
    return -1;
  }
  return static_cast<int>(bytesRead);
#else
  int ret = read(_serialFd, buf, len);
  return (ret < 0) ? -1 : ret;
#endif
}

void LidarDevice::CloseSerialPort() {
#ifdef _WIN32
  if (_hSerial != INVALID_HANDLE_VALUE) {
    CloseHandle(_hSerial);
    _hSerial = INVALID_HANDLE_VALUE;
  }
#else
  if (_serialFd >= 0) {
    close(_serialFd);
    _serialFd = -1;
  }
#endif
}

namespace {

// 与 SerialProtocolConstants 对齐，单路 ReadFromSerialThread 复用同一套魔术数/尺寸
constexpr uint8_t kSerialMagic0 = SERIAL_DATA_MAGIC_0;
constexpr uint8_t kSerialMagic1 = SERIAL_DATA_MAGIC_1;
constexpr size_t kSerialHeaderSize = SERIAL_DATA_HEADER_SIZE;
constexpr size_t kSerialBufferSize = SERIAL_DATA_RX_BUFFER_SIZE;

size_t FindNextSerialMagic(const uint8_t *data, size_t pos, size_t start) {
  for (size_t i = start; i + 1 < pos; ++i) {
    if (data[i] == kSerialMagic0 && data[i + 1] == kSerialMagic1)
      return i;
  }
  return pos;
}

void DiscardSerialBufferPrefix(std::vector<uint8_t> &buffer, size_t &pos,
                               size_t discard_end) {
  if (discard_end >= pos) {
    if (pos > 0 && buffer[pos - 1] == kSerialMagic0) {
      buffer[0] = kSerialMagic0;
      pos = 1;
    } else {
      pos = 0;
    }
    return;
  }
  memmove(buffer.data(), buffer.data() + discard_end, pos - discard_end);
  pos -= discard_end;
}

} // namespace

size_t LidarDevice::ResolveSerialPacketLength(uint8_t pkgType,
                                              uint8_t echoMode) const {
  constexpr size_t LEN_IMU = 34;
  constexpr size_t LEN_DIF = SERIAL_DIF_FRAME_SIZE;
  constexpr size_t LEN_POINT_SINGLE_24 = 96;
  constexpr size_t LEN_POINT_DUAL_24 = 168;
  constexpr size_t LEN_POINT_SINGLE_16 = 72;
  constexpr size_t LEN_POINT_DUAL_16 = 120;

  switch (pkgType) {
  case 0x01: {
    const bool isSingleEchoMode = (echoMode < 3);
    const bool isDualEchoMode = (echoMode >= 3 && echoMode <= 6);
    if (_lidarType == LT_TW360S_24_serialPort_B) {
      if (isSingleEchoMode)
        return LEN_POINT_SINGLE_24;
      if (isDualEchoMode)
        return LEN_POINT_DUAL_24;
    } else if (_lidarType == LT_TW360S_16_serialPort_A2) {
      if (isSingleEchoMode)
        return LEN_POINT_SINGLE_16;
      if (isDualEchoMode)
        return LEN_POINT_DUAL_16;
    }
    return 0;
  }
  case 0x02:
    return LEN_IMU;
  case 0x03:
    return LEN_DIF;
  default:
    return 0;
  }
}

UDPPackage::Ptr LidarDevice::AcquireSerialOutputPackage() {
  // 仅取空闲包；池耗尽时由调用方静默丢包，不抢队列、不上报异常
  return _packageList.PopFreePackage();
}

UDPPackage::Ptr LidarDevice::AcquireSerialAuxPackage() {
  auto pkg = _auxPackageList.PopFreePackage();
  if (pkg) {
    return pkg;
  }
  pkg = _auxPackageList.PopPackage();
  if (pkg) {
    ReportException(Exception(
      TIPS_SERIAL_POOL_FALLBACK,
      "serial aux pool fallback: dropped oldest imu/dif packet"));
  }
  return pkg;
}

void LidarDevice::DispatchSerialPackage(const UDPPackage::Ptr &pkg,
                                        uint8_t pkgType) {
  CalNowTime(pkg);
  _packageList.PushPackage(pkg);
  if (_enableUdpRecording) {
    _recordQueue.PushRecordPackage(pkg);
  }
  if (pkgType == 0x01 && _isWaitingPCF.load()) {
    std::lock_guard<std::mutex> lock(_pcfMutex);
    _pcfDataReceived.store(true);
    _pcfCV.notify_all();
    if (_pcfCallback)
      _pcfCallback(true);
  }
}

void LidarDevice::DispatchSerialAuxPackage(const UDPPackage::Ptr &pkg) {
  CalNowTime(pkg);
  _auxPackageList.PushPackage(pkg);
  if (_enableUdpRecording) {
    _recordQueue.PushRecordPackage(pkg);
  }
}

void LidarDevice::ReadFromSerialThread() {
  if (!OpenSerialPort()) {
    UnifiedLog("TW_ERR", "Open serial port failed.");
    return;
  }

  std::vector<uint8_t> buffer(kSerialBufferSize);
  size_t pos = 0;

  while (_run) {
    if (pos >= kSerialBufferSize) {
      const size_t next =
        FindNextSerialMagic(buffer.data(), pos, 0);
      DiscardSerialBufferPrefix(buffer, pos, next);
      // ReportException(Exception(TIPS_SERIAL_BUFFER_OVERFLOW,
      //                          "serial rx buffer full, forced resync"));
      CheckAndSetExceptionFlag();
    }

    const int read_len = static_cast<int>(kSerialBufferSize - pos);
    if (read_len <= 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    const int n = ReadFromSerial(buffer.data() + pos, read_len);
    if (n <= 0) {
      // 无新数据时一律休眠，避免busy-loop
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    pos += static_cast<size_t>(n);

    while (pos >= 2) {
      if (buffer[0] != kSerialMagic0 || buffer[1] != kSerialMagic1) {
        const size_t next = FindNextSerialMagic(buffer.data(), pos, 1);
        if (next < pos) {
          DiscardSerialBufferPrefix(buffer, pos, next);
        } else {
          DiscardSerialBufferPrefix(buffer, pos, pos);
        }
        // ReportException(Exception(TIPS_SERIAL_SYNC_LOSS,
        //                          "serial rx invalid header, resync"));
        continue;
      }

      if (pos < kSerialHeaderSize)
        break;

      const uint8_t pkgType = buffer[14];
      const uint8_t echoMode = buffer[15];
      const size_t currentPacketLen =
        ResolveSerialPacketLength(pkgType, echoMode);

      if (currentPacketLen == 0) {
        const size_t next = FindNextSerialMagic(buffer.data(), pos, 1);
        if (next > 1 && next < pos) {
          DiscardSerialBufferPrefix(buffer, pos, next);
        } else if (pos >= 1) {
          DiscardSerialBufferPrefix(buffer, pos, 1);
        } else {
          pos = 0;
        }
        // ReportException(Exception(
        //     TIPS_SERIAL_SYNC_LOSS,
        //     "serial rx invalid packet type or echo mode"));
        continue;
      }

      if (pos < currentPacketLen)
        break;

      if (pkgType == 0x01 &&
          !VerifySerialPointCloudCrc(buffer.data(), currentPacketLen)) {
        // ReportException(Exception(TIPS_SERIAL_CRC_FAIL,
        //                          "serial point cloud CRC verify failed"));
        const size_t next = FindNextSerialMagic(buffer.data(), pos, 2);
        if (next < pos) {
          DiscardSerialBufferPrefix(buffer, pos, next);
        } else {
          DiscardSerialBufferPrefix(buffer, pos, 2);
        }
        continue;
      }

      // IMU/DIF 包尾校验：固定 0xCC 0xCC
      if ((pkgType == 0x02 || pkgType == 0x03) && !VerifySerialPointCloudCrc(buffer.data(), currentPacketLen) && !VerifySerialImuDifTail(buffer.data(), currentPacketLen)) {
        const size_t next = FindNextSerialMagic(buffer.data(), pos, 1);
        if (next > 1 && next < pos) {
          DiscardSerialBufferPrefix(buffer, pos, next);
        } else if (pos >= 1) {
          DiscardSerialBufferPrefix(buffer, pos, 1);
        } else {
          pos = 0;
        }
        continue;
      }

      // 池耗尽时静默丢包（点云）；IMU/DIF 走独立辅助队列，避免被点云解算阻塞
      if (pkgType == SERIAL_PACKET_TYPE_IMU ||
          pkgType == SERIAL_PACKET_TYPE_DIF) {
        DispatchSerialAuxPackageFromBuffer(buffer.data(), currentPacketLen);
      } else {
        auto pkg = AcquireSerialOutputPackage();
        if (pkg) {
          memcpy(pkg->m_szData, buffer.data(), currentPacketLen);
          pkg->m_length = static_cast<int>(currentPacketLen);
          DispatchSerialPackage(pkg, pkgType);
        }
      }

      memmove(buffer.data(), buffer.data() + currentPacketLen,
              pos - currentPacketLen);
      pos -= currentPacketLen;
    }
  }

  CloseSerialPort();
}

bool LidarDevice::Decode_serialport_IMU(const UDPPackage::Ptr &pkg) {
  const char *data = pkg->m_szData;

  // 解析时间戳
  unsigned int timestamp_sec = 0;
  unsigned int timestamp_usec = 0;
  timestamp_sec = FourHexToInt(data[6], data[7], data[8], data[9]);
  timestamp_usec = FourHexToInt(data[10], data[11], data[12], data[13]);

  // 解析IMU数据
  IMUData imu_data;
  imu_data.stamp = timestamp_sec * 1000000ULL + timestamp_usec;

  // IMU帧计数 (byte 16-17)
  uint16_t imu_frame_count =
    (static_cast<uint16_t>(static_cast<uint8_t>(data[16])) << 8) | static_cast<uint8_t>(data[17]);

  // 解析IMU型号 0x64: SCS3301 0x61: ICM42607
  uint8_t imu_type = static_cast<uint8_t>(data[15]);

  // 角速度系数 (byte 18)
  uint8_t gyro_factor = static_cast<uint8_t>(data[18]);
  float gyro_scale = 1.0f;
  if (imu_type == 0x64 || imu_type == 0x6C) {
    gyro_scale = gyro_factor < 4 ? gyro_scale_table_scs3301[gyro_factor] : gyro_scale_table_scs3301[0];
  } else {
    gyro_scale = gyro_factor < 8 ? gyro_scale_table_icm42607[gyro_factor] : gyro_scale_table_icm42607[0];
  }

  // 角速度 (byte 19-24, signed 16-bit)
  int16_t gyro_x_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[19])) << 8) | static_cast<uint8_t>(data[20]);
  int16_t gyro_y_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[21])) << 8) | static_cast<uint8_t>(data[22]);
  int16_t gyro_z_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[23])) << 8) | static_cast<uint8_t>(data[24]);

  // 角速度转换为rad/s (与网络IMU数据保持一致)
  imu_data.angular_velocity[0] = gyro_x_raw * gyro_scale * m_calRA; // °/s转换为rad/s
  imu_data.angular_velocity[1] = gyro_y_raw * gyro_scale * m_calRA;
  imu_data.angular_velocity[2] = gyro_z_raw * gyro_scale * m_calRA;

  // 加速度系数 (byte 25)
  uint8_t accel_fs_sel = static_cast<uint8_t>(data[25]);
  float accel_scale = 1.0f;
  switch (accel_fs_sel) {
  case 0:
    accel_scale = 1.0f / 2048.0f;
    break;
  case 1:
    accel_scale = 1.0f / 4096.0f;
    break;
  case 2:
    accel_scale = 1.0f / 8192.0f;
    break;
  case 3:
    accel_scale = 1.0f / 16384.0f;
    break;
  default:
    accel_scale = 1.0f / 2048.0f;
    break;
  }

  // 加速度 (byte 26-31, signed 16-bit)
  int16_t accel_x_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[26])) << 8) | static_cast<uint8_t>(data[27]);
  int16_t accel_y_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[28])) << 8) | static_cast<uint8_t>(data[29]);
  int16_t accel_z_raw =
    (static_cast<int16_t>(static_cast<uint8_t>(data[30])) << 8) | static_cast<uint8_t>(data[31]);

  // 加速度转换 (与网络IMU数据保持一致)
  if (_calGToMs2) {
    imu_data.linear_acceleration[0] =
      accel_x_raw * accel_scale * m_calGToMs2; // g转换为m/s²
    imu_data.linear_acceleration[1] = accel_y_raw * accel_scale * m_calGToMs2;
    imu_data.linear_acceleration[2] = accel_z_raw * accel_scale * m_calGToMs2;
  } else {
    imu_data.linear_acceleration[0] = accel_x_raw * accel_scale; // g
    imu_data.linear_acceleration[1] = accel_y_raw * accel_scale;
    imu_data.linear_acceleration[2] = accel_z_raw * accel_scale;
  }

  // 调用IMU回调 (与网络IMU数据保持一致)；串口波特率确定后即入队，不做 _isLidarReady 门控
  _lidarObserver->OnIMU(_lidarInfo, imu_data);

  // 每100帧打印一次IMU数据
  // static int imu_print_counter = 0;
  // if (++imu_print_counter >= 20) {
  //     std::cout << "[IMU] Frame:" << imu_frame_count
  //               << " Gyro(" << imu_data.angular_velocity[0] << ","
  //               << imu_data.angular_velocity[1] << ","
  //               << imu_data.angular_velocity[2] << ")"
  //               << " Accel_origin(" << accel_x_raw << "," << accel_y_raw << "," << accel_z_raw << ")"
  //               << " Accel_scaled(" << imu_data.linear_acceleration[0] << ","
  //               << imu_data.linear_acceleration[1] << ","
  //               << imu_data.linear_acceleration[2] << ")"
  //               << " Scale:" << accel_scale
  //               << " calGToMs2:" << m_calGToMs2
  //               << std::endl;
  //     imu_print_counter = 0;
  // }

  return true;
}

bool LidarDevice::DecodeTW360S_16_serialport_A2(const char *udpData,
                                                unsigned int *sec,
                                                unsigned int *usec,
                                                float *maxAngle,
                                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) { // 离线用
    UseDecodeTW360S_16_serialport_A2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    // 在线+离线加载pcap包用
    bool frameSplit =
      UseDecodeTW360S_16_serialport_A2(udpData, points, sec, usec, maxAngle);

    if (!maxAngle) { // 在线用
      return PublishOnlineSerialPoints(points, frameSplit, frameIndex, framed);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360S_16_serialport_A2_2(const char *udpData,
                                                  unsigned int *sec,
                                                  unsigned int *usec,
                                                  float *maxAngle,
                                                  uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) { // 离线用
    UseDecodeTW360S_16_serialport_A2_2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    // 在线+离线加载pcap包用
    bool frameSplit =
      UseDecodeTW360S_16_serialport_A2_2(udpData, points, sec, usec, maxAngle);

    if (!maxAngle) { // 在线用
      return PublishOnlineSerialPoints(points, frameSplit, frameIndex, framed);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360S_24_serialport_B(const char *udpData,
                                               unsigned int *sec,
                                               unsigned int *usec,
                                               float *maxAngle,
                                               uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) { // 离线用
    UseDecodeTW360S_24_serialport_B(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    // 在线+离线加载pcap包用
    bool frameSplit =
      UseDecodeTW360S_24_serialport_B(udpData, points, sec, usec, maxAngle);

    if (!maxAngle) { // 在线用
      return PublishOnlineSerialPoints(points, frameSplit, frameIndex, framed);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360S_24_serialport_B_2(const char *udpData,
                                                 unsigned int *sec,
                                                 unsigned int *usec,
                                                 float *maxAngle,
                                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) { // 离线用
    UseDecodeTW360S_24_serialport_B_2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    // 在线+离线加载pcap包用
    bool frameSplit =
      UseDecodeTW360S_24_serialport_B_2(udpData, points, sec, usec, maxAngle);

    if (!maxAngle) { // 在线用
      return PublishOnlineSerialPoints(points, frameSplit, frameIndex, framed);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::UseDecodeTW360S_16_serialport_A2(const char *serialData,
                                                   TWPointCloud::Points &points,
                                                   unsigned int *sec,
                                                   unsigned int *usec,
                                                   float *maxAngle) {
  // 上位机解析pcap包用，只需要知道分帧位置即可返回
  if (maxAngle != nullptr) {
    return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
  }

  // 解析雷达时间戳
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond = FourHexToInt(serialData[6], serialData[7], serialData[8],
                               serialData[9]);
    blockMicrosecond = FourHexToInt(serialData[10], serialData[11],
                                    serialData[12], serialData[13]);
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;

  // 包级基准时间的总微秒；每个点在此外加 6.5us×(ch+1)，用 uint64 统一进位，避免循环内改秒/微秒导致后续通道基准错乱
  const uint64_t block_total_us = static_cast<uint64_t>(blockSecond_out) * 1000000ULL + static_cast<uint64_t>(blockMicrosecond_out);

  int frame_cycle_cout = TwoHextoInt(serialData[16], serialData[17]); // 帧号
  int pkg_cycle_cout = TwoHextoInt(serialData[18], serialData[19]);   // 包号

  // 原始角度 β
  uint16_t angle_raw =
    static_cast<uint16_t>((static_cast<unsigned char>(serialData[20]) << 8) | static_cast<unsigned char>(serialData[21]));

  // 接收器件阵列中心位置与雷达X轴的顺时针旋转角度值 α = 360 - β
  double horizontalAngle = 360 - angle_raw * 0.01;

  constexpr int DATA_START = 22;
  for (int ch = 0; ch < 16; ++ch) {
    int offset = DATA_START + ch * 3;

    // 6.5*(ch+1) 微秒：用半微秒整数四舍五入到整微秒，秒边界自动由 point_total_us 进位处理
    const uint64_t k = static_cast<uint64_t>(ch + 1);
    const uint64_t point_total_us = (2ULL * block_total_us + 13ULL * k + 1ULL) / 2ULL;

    uint16_t dist_raw = static_cast<uint16_t>((static_cast<unsigned char>(serialData[offset + 0]) << 8) | static_cast<unsigned char>(serialData[offset + 1]));

    unsigned char intensity = static_cast<unsigned char>(serialData[offset + 2]);

    // 物方主点到目标的距离值，雷达输出的实测距离 r
    double distance = dist_raw * m_calSimpleFPGA_TW360S;

    double horizontalAngle_modify =
      horizontalAngle + m_horizontalChannelAngle_S360_A2_16_deg[ch];
    double horizontalAngle_display = angle_raw * 0.01 - m_horizontalChannelAngle_S360_A2_16_deg[ch];
    if (horizontalAngle_display < 0) {
      horizontalAngle_display += 360;
    }
    if (horizontalAngle_display > 360) {
      horizontalAngle_display -= 360;
    }
    double cos_alpha = getTW360Cos(horizontalAngle_modify);
    double sin_alpha = getTW360Sin(horizontalAngle_modify);
    double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0_S360_A2);
    double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0_S360_A2);

    TWPoint pt;
    pt.channel = ch + 1;
    pt.angle = horizontalAngle_display;
    pt.angle_raw = angle_raw * 0.01;
    pt.mirror = 1;
    pt.echo = 1;
    pt.t_sec = static_cast<unsigned int>(point_total_us / 1000000ULL);
    pt.t_usec = static_cast<unsigned int>(point_total_us % 1000000ULL);

    pt.x =
      distance * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * cos_alpha + m_R_S360_A2 * cos_horialpha0;
    pt.y =
      distance * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * sin_alpha + m_R_S360_A2 * sin_horialpha0;
    pt.z =
      distance * m_verticalChannelAngle_TW360S_16_sin_vA_RA[ch] + m_Z_S360_A2;

    pt.distance_raw = dist_raw;

    double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

    pt.distance = distanceReal;
    pt.intensity = static_cast<float>(intensity);

    pt.pulse = static_cast<double>(intensity) * 0.128;
    pt.confidence = (intensity > 0) ? 1 : 0;
    pt.state = 0;
    pt.label = 0;
    pt.cycle_count = frame_cycle_cout;

    // 每100包打印一次当前包第一个点信息
    // if (pkg_cycle_cout > 0 && (pkg_cycle_cout % 100 == 0)) {
    //     if (!points.empty()) {
    //       const TWPoint &sample = points.front();
    //       std::cout << "[TW360S_16_serialport_A2] frame=" << frame_cycle_cout
    //                 << " pkg=" << pkg_cycle_cout
    //                 << " points=" << points.size()
    //                 << " ch=" << sample.channel
    //                 << " echo=" << sample.echo
    //                 << " angle=" << sample.angle
    //                 << " xyz=(" << sample.x << "," << sample.y << "," << sample.z
    //                 << ")"
    //                 << " dist=" << sample.distance
    //                 << " intensity=" << sample.intensity << std::endl;
    //     }
    //   }

    points.push_back(std::move(pt));
  }

  return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
}

bool LidarDevice::UseDecodeTW360S_16_serialport_A2_2(const char *serialData,
                                                     TWPointCloud::Points &points,
                                                     unsigned int *sec,
                                                     unsigned int *usec,
                                                     float *maxAngle) {
  // 上位机解析pcap包用，只需要知道分帧位置即可返回
  if (maxAngle != nullptr) {
    return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
  }
  // 解析雷达时间戳
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond = FourHexToInt(serialData[6], serialData[7], serialData[8],
                               serialData[9]);
    blockMicrosecond = FourHexToInt(serialData[10], serialData[11],
                                    serialData[12], serialData[13]);
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;

  // 包级基准时间的总微秒；每个点在此外加 6.5us×(ch+1)，用 uint64 统一进位，避免循环内改秒/微秒导致后续通道基准错乱
  const uint64_t block_total_us = static_cast<uint64_t>(blockSecond_out) * 1000000ULL + static_cast<uint64_t>(blockMicrosecond_out);

  int frame_cycle_cout = TwoHextoInt(serialData[16], serialData[17]); // 帧号
  int pkg_cycle_cout = TwoHextoInt(serialData[18], serialData[19]);   // 包号

  uint16_t angle_raw =
    static_cast<uint16_t>((static_cast<unsigned char>(serialData[20]) << 8) | static_cast<unsigned char>(serialData[21]));

  // 接收器件阵列中心位置与雷达X轴的顺时针旋转角度值 α = 360 - β
  double horizontalAngle = 360 - angle_raw * 0.01;

  constexpr int DATA_START = 22;
  for (int ch = 0; ch < 16; ++ch) {
    int offset = DATA_START + ch * 6;

    // 6.5*(ch+1) 微秒：用半微秒整数四舍五入到整微秒，秒边界自动由 point_total_us 进位处理
    const uint64_t k = static_cast<uint64_t>(ch + 1);
    const uint64_t point_total_us = (2ULL * block_total_us + 13ULL * k + 1ULL) / 2ULL;
    uint16_t dist_raw1 = static_cast<uint16_t>(
      (static_cast<unsigned char>(serialData[offset + 0]) << 8) | static_cast<unsigned char>(serialData[offset + 1]));
    // 强度：1字节
    unsigned char intensity1 =
      static_cast<unsigned char>(serialData[offset + 2]);

    uint16_t dist_raw2 = static_cast<uint16_t>(
      (static_cast<unsigned char>(serialData[offset + 3]) << 8) | static_cast<unsigned char>(serialData[offset + 4]));
    // 强度：1字节
    unsigned char intensity2 =
      static_cast<unsigned char>(serialData[offset + 5]);

    double distance1 = dist_raw1 * m_calSimpleFPGA_TW360S;

    double distance2 = dist_raw2 * m_calSimpleFPGA_TW360S;

    // double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
    double horizontalAngle_modify =
      horizontalAngle + m_horizontalChannelAngle_S360_A2_16_deg[ch];
    double horizontalAngle_display = angle_raw * 0.01 - m_horizontalChannelAngle_S360_A2_16_deg[ch];
    if (horizontalAngle_display < 0) {
      horizontalAngle_display += 360;
    }
    if (horizontalAngle_display > 360) {
      horizontalAngle_display -= 360;
    }
    double cos_alpha = getTW360Cos(horizontalAngle_modify);
    double sin_alpha = getTW360Sin(horizontalAngle_modify);
    double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0_S360_A2);
    double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0_S360_A2);

    TWPoint pt;
    pt.channel = ch + 1;
    pt.angle = horizontalAngle_display;
    pt.angle_raw = angle_raw * 0.01;
    pt.mirror = 1;

    pt.t_sec = static_cast<unsigned int>(point_total_us / 1000000ULL);
    pt.t_usec = static_cast<unsigned int>(point_total_us % 1000000ULL);
    // std::cout << "pt.t_sec: " << pt.t_sec << " pt.t_usec: " << pt.t_usec << std::endl;

    if (_echoNum & Echo1) {
      //   if (pkg_cycle_cout > 0 && (pkg_cycle_cout % 100 == 0)) {
      // std::cout << "[TW360S_16_serialport_2 echo1] distance1=" << distance1
      //           << " distance2=" << distance2
      //           << " intensity1=" << static_cast<float>(intensity1)
      //           << " intensity2=" << static_cast<float>(intensity2)
      //           << " cos_alpha=" << cos_alpha
      //           << " sin_alpha=" << sin_alpha << std::endl;
      //   }
      pt.x =
        distance1 * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * cos_alpha + m_R_S360_A2 * cos_horialpha0;
      pt.y =
        distance1 * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * sin_alpha + m_R_S360_A2 * sin_horialpha0;
      pt.z =
        distance1 * m_verticalChannelAngle_TW360S_16_sin_vA_RA[ch] + m_Z_S360_A2;

      pt.distance_raw = dist_raw1;

      double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

      pt.distance = distanceReal;
      pt.intensity = static_cast<float>(intensity1);

      pt.pulse = static_cast<double>(intensity1) * 0.128;
      pt.confidence = (intensity1 > 0) ? 1 : 0;
      pt.state = 0;
      pt.label = 0;
      pt.cycle_count = frame_cycle_cout;
      pt.echo = 1;
      // std::cout << "========================" << pt.x << " " << pt.y << " "
      //           << pt.z << " " << pt.distance << " " << std::endl;
      points.push_back(std::move(pt));
    }

    if (_echoNum & Echo2) {
      //   if (pkg_cycle_cout > 0 && (pkg_cycle_cout % 100 == 0)) {
      // std::cout << "[TW360S_16_serialport_2 echo2] distance1=" << distance1
      //           << " distance2=" << distance2
      //           << " intensity1=" << static_cast<float>(intensity1)
      //           << " intensity2=" << static_cast<float>(intensity2)
      //           << " cos_alpha=" << cos_alpha
      //           << " sin_alpha=" << sin_alpha << std::endl;
      //   }
      pt.x =
        distance2 * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * cos_alpha + m_R_S360_A2 * cos_horialpha0;
      pt.y =
        distance2 * m_verticalChannelAngle_TW360S_16_cos_vA_RA[ch] * sin_alpha + m_R_S360_A2 * sin_horialpha0;
      pt.z =
        distance2 * m_verticalChannelAngle_TW360S_16_sin_vA_RA[ch] + m_Z_S360_A2;

      pt.distance_raw = dist_raw2;

      double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

      pt.distance = distanceReal;
      pt.intensity = static_cast<float>(intensity2);

      pt.pulse = static_cast<double>(intensity2) * 0.128;
      pt.confidence = (intensity2 > 0) ? 1 : 0;
      pt.state = 0;
      pt.label = 0;
      pt.cycle_count = frame_cycle_cout;
      pt.echo = 2;
      // std::cout << "========================" << pt.x << " " << pt.y << " "
      //           << pt.z << " " << pt.distance << " " << std::endl;
      points.push_back(std::move(pt));
    }
  }

  return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
}

bool LidarDevice::UseDecodeTW360S_24_serialport_B(const char *serialData,
                                                  TWPointCloud::Points &points,
                                                  unsigned int *sec,
                                                  unsigned int *usec,
                                                  float *maxAngle) {
  // 上位机解析pcap包用，只需要知道分帧位置即可返回
  if (maxAngle != nullptr) {
    return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
  }
  // 解析雷达时间戳
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond = FourHexToInt(serialData[6], serialData[7], serialData[8],
                               serialData[9]);
    blockMicrosecond = FourHexToInt(serialData[10], serialData[11],
                                    serialData[12], serialData[13]);
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;

  // 包级基准时间的总微秒；每个点在此外加 6.5us×(ch+1)，用 uint64 统一进位，避免循环内改秒/微秒导致后续通道基准错乱
  const uint64_t block_total_us = static_cast<uint64_t>(blockSecond_out) * 1000000ULL + static_cast<uint64_t>(blockMicrosecond_out);

  int frame_cycle_cout = TwoHextoInt(serialData[16], serialData[17]); // 帧号
  int pkg_cycle_cout = TwoHextoInt(serialData[18], serialData[19]);   // 包号

  // 原始角度 β
  uint16_t angle_raw =
    static_cast<uint16_t>((static_cast<unsigned char>(serialData[20]) << 8) | static_cast<unsigned char>(serialData[21]));

  // 接收器件阵列中心位置与雷达X轴的顺时针旋转角度值 α = 360 - β
  double horizontalAngle = 360 - angle_raw * 0.01;
  // double horizontalAngle = angle_raw * 0.01;
  // std::cout << horizontalAngle << std::endl;

  constexpr int DATA_START = 22;
  for (int ch = 0; ch < 24; ++ch) {
    int offset = DATA_START + ch * 3;

    // 6.5*(ch+1) 微秒：用半微秒整数四舍五入到整微秒，秒边界自动由 point_total_us 进位处理
    const uint64_t k = static_cast<uint64_t>(ch + 1);
    const uint64_t point_total_us = (2ULL * block_total_us + 13ULL * k + 1ULL) / 2ULL;

    uint16_t dist_raw = static_cast<uint16_t>(
      (static_cast<unsigned char>(serialData[offset + 0]) << 8) | static_cast<unsigned char>(serialData[offset + 1]));

    // 强度：1字节
    unsigned char intensity =
        static_cast<unsigned char>(serialData[offset + 2]);
    
    // 物方主点到目标的距离值，雷达输出的实测距离 r
    const double distance = dist_raw * m_calSimpleFPGA_TW360S;

    // double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
    double horizontalAngle_modify =
      horizontalAngle + GetS24BHorizontalChannelAngle(ch);
    double horizontalAngle_display =
        angle_raw * 0.01 - GetS24BHorizontalChannelAngle(ch);
    double cos_alpha = getTW360Cos(horizontalAngle_modify);
    double sin_alpha = getTW360Sin(horizontalAngle_modify);
    double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0_S24_B);
    double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0_S24_B);
    if (horizontalAngle_display < 0) {
      horizontalAngle_display += 360;
    }
    if (horizontalAngle_display > 360) {
      horizontalAngle_display -= 360;
    }
    TWPoint pt;
    pt.channel = ch + 1;
    pt.angle = horizontalAngle_display;
    pt.angle_raw = angle_raw * 0.01;
    pt.mirror = 1;
    pt.echo = 1;
    pt.t_sec = static_cast<unsigned int>(point_total_us / 1000000ULL);
    pt.t_usec = static_cast<unsigned int>(point_total_us % 1000000ULL);

    pt.x =
      distance * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * cos_alpha + m_R_S24_B * cos_horialpha0;
    pt.y =
      distance * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * sin_alpha + m_R_S24_B * sin_horialpha0;
    pt.z =
      distance * m_verticalChannelAngle_TW360S_24_sin_vA_RA[ch] + m_Z_S24_B;

    pt.distance_raw = dist_raw;

    // 距离为0的点，置点坐标为原点
    if(distance == 0) {
      pt.x = 0;
      pt.y = 0;
      pt.z = 0;
    }

    double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

    pt.distance = distanceReal;
    pt.intensity = static_cast<float>(intensity);

    pt.pulse = static_cast<double>(intensity) * 0.128;
    pt.confidence = (intensity > 0) ? 1 : 0;
    pt.state = 0;
    pt.label = 0;
    pt.cycle_count = frame_cycle_cout;
    points.push_back(std::move(pt));
  }

  return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
}

bool LidarDevice::UseDecodeTW360S_24_serialport_B_2(const char *serialData,
                                                    TWPointCloud::Points &points,
                                                    unsigned int *sec,
                                                    unsigned int *usec,
                                                    float *maxAngle) {
  // 上位机解析pcap包用，只需要知道分帧位置即可返回
  if (maxAngle != nullptr) {
    return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
  }
  // 解析雷达时间戳
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond = FourHexToInt(serialData[6], serialData[7], serialData[8],
                               serialData[9]);
    blockMicrosecond = FourHexToInt(serialData[10], serialData[11],
                                    serialData[12], serialData[13]);
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;

  // 包级基准时间的总微秒；每个点在此外加 6.5us×(ch+1)，用 uint64 统一进位，避免循环内改秒/微秒导致后续通道基准错乱
  const uint64_t block_total_us = static_cast<uint64_t>(blockSecond_out) * 1000000ULL + static_cast<uint64_t>(blockMicrosecond_out);

  int frame_cycle_cout = TwoHextoInt(serialData[16], serialData[17]); // 帧号
  int pkg_cycle_cout = TwoHextoInt(serialData[18], serialData[19]);   // 包号

  // 原始角度 β
  uint16_t angle_raw =
    static_cast<uint16_t>((static_cast<unsigned char>(serialData[20]) << 8) | static_cast<unsigned char>(serialData[21]));

  // 接收器件阵列中心位置与雷达X轴的顺时针旋转角度值 α = 360 - β
  double horizontalAngle = 360 - angle_raw * 0.01;
  // std::cout << horizontalAngle << std::endl;

  constexpr int DATA_START = 22;
  for (int ch = 0; ch < 24; ++ch) {
    int offset = DATA_START + ch * 6;

    // 6.5*(ch+1) 微秒：用半微秒整数四舍五入到整微秒，秒边界自动由 point_total_us 进位处理
    const uint64_t k = static_cast<uint64_t>(ch + 1);
    const uint64_t point_total_us = (2ULL * block_total_us + 13ULL * k + 1ULL) / 2ULL;

    uint16_t dist_raw1 = static_cast<uint16_t>(
      (static_cast<unsigned char>(serialData[offset + 0]) << 8) | static_cast<unsigned char>(serialData[offset + 1]));
    // 强度：1字节
    unsigned char intensity1 =
      static_cast<unsigned char>(serialData[offset + 2]);

    uint16_t dist_raw2 = static_cast<uint16_t>(
      (static_cast<unsigned char>(serialData[offset + 3]) << 8) | static_cast<unsigned char>(serialData[offset + 4]));
    // 强度：1字节
    unsigned char intensity2 =
      static_cast<unsigned char>(serialData[offset + 5]);

    const double distance1 = dist_raw1 * m_calSimpleFPGA_TW360S;
    const double distance2 = dist_raw2 * m_calSimpleFPGA_TW360S;

    // double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
    double horizontalAngle_modify =
      horizontalAngle + GetS24BHorizontalChannelAngle(ch);
    double horizontalAngle_display =
      angle_raw * 0.01 - GetS24BHorizontalChannelAngle(ch);
    if (horizontalAngle_display < 0) {
      horizontalAngle_display += 360;
    }
    if (horizontalAngle_display > 360) {
      horizontalAngle_display -= 360;
    }
    double cos_alpha = getTW360Cos(horizontalAngle_modify);
    double sin_alpha = getTW360Sin(horizontalAngle_modify);
    double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0_S24_B);
    double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0_S24_B);

    TWPoint pt;
    pt.channel = ch + 1;
    pt.angle = horizontalAngle_display;
    pt.angle_raw = angle_raw * 0.01;
    pt.mirror = 1;
    pt.t_sec = static_cast<unsigned int>(point_total_us / 1000000ULL);
    pt.t_usec = static_cast<unsigned int>(point_total_us % 1000000ULL);

    if (_echoNum & Echo1) {
      pt.x =
        distance1 * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * cos_alpha + m_R_S24_B * cos_horialpha0;
      pt.y =
        distance1 * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * sin_alpha + m_R_S24_B * sin_horialpha0;
      pt.z =
        distance1 * m_verticalChannelAngle_TW360S_24_sin_vA_RA[ch] + m_Z_S24_B;

      pt.distance_raw = dist_raw1;

      // 距离为0的点，置点坐标为原点
      if (distance1 == 0) {
        pt.x = 0;
        pt.y = 0;
        pt.z = 0;
      }

      double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

      pt.distance = distanceReal;
      pt.intensity = static_cast<float>(intensity1);

      pt.pulse = static_cast<double>(intensity1) * 0.128;
      pt.confidence = (intensity1 > 0) ? 1 : 0;
      pt.state = 0;
      pt.label = 0;
      pt.cycle_count = frame_cycle_cout;
      pt.echo = 1;
      points.push_back(std::move(pt));
    }

    if (_echoNum & Echo2) {
      pt.x =
        distance2 * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * cos_alpha + m_R_S24_B * cos_horialpha0;
      pt.y =
        distance2 * m_verticalChannelAngle_TW360S_24_cos_vA_RA[ch] * sin_alpha + m_R_S24_B * sin_horialpha0;
      pt.z =
        distance2 * m_verticalChannelAngle_TW360S_24_sin_vA_RA[ch] + m_Z_S24_B;

      pt.distance_raw = dist_raw2;

      // 距离为0的点，置点坐标为原点
      if (distance2 == 0) {
        pt.x = 0;
        pt.y = 0;
        pt.z = 0;
      }

      double distanceReal = sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);

      pt.distance = distanceReal;
      pt.intensity = static_cast<float>(intensity2);

      pt.pulse = static_cast<double>(intensity2) * 0.128;
      pt.confidence = (intensity2 > 0) ? 1 : 0;
      pt.state = 0;
      pt.label = 0;
      pt.cycle_count = frame_cycle_cout;
      pt.echo = 2;
      points.push_back(std::move(pt));
    }
  }

  // 每100包打印一次当前包第一个点信息
  // if (pkg_cycle_cout > 0 && (pkg_cycle_cout % 1 == 0)) {
  //     if (!points.empty()) {
  //       const TWPoint &sample = points.front();
  //       std::cout << "[TW360S_24_serialport_2] frame=" << frame_cycle_cout
  //                 << " pkg=" << pkg_cycle_cout
  //                 << " points=" << points.size()
  //                 << " ch=" << sample.channel
  //                 << " echo=" << sample.echo
  //                 << " angle=" << sample.angle
  //                 << " xyz=(" << sample.x << "," << sample.y << "," << sample.z
  //                 << ")"
  //                 << " dist=" << sample.distance
  //                 << " intensity=" << sample.intensity << std::endl;
  //     }
  //   }

  return CalculateFrameBoundaryForSerial(serialData, maxAngle, 16, 17, 18, 19);
}

//-------------------------------------------------------------------------------------------------------

bool LidarDevice::PointCloudCallback(TWPointCloud::Points &points,
                                     float *maxAngle, int mirror, int leftRight,
                                     int value) {
  bool onFrame = false;
  if (_isLidarReady) {
    if (_lidarAlgo && !maxAngle && points[0].angle != 0) // 空包的水平角度是0，不进入算法
      _lidarAlgo->Process(points);

    _validPointsTimes++;
    _udp_count++;
    int pointSize = points.size();
    for (int i = 0; i < pointSize; i++) {
      TWPoint &point = points[i];

      //  组帧条件
      if ((point.angle < m_startAngle && (value == -1 ? true : IsEqualityFloat3(0.0, point.x)) && (mirror == -1 ? true : mirror == point.mirror) && (leftRight == -1 ? true : leftRight == point.left_right)) && _pointCloudPtr->size() > 50 && _validPointsTimes > 50) {
        _has_framed_angle = true;
        _has_framed_cycle_count = true;
      }
      if (_pre_cycle_count != point.cycle_count && _pointCloudPtr->size() > 50 && _validPointsTimes > 50) {
        if (!_has_framed_angle)
          _has_framed_cycle_count = true;
        else {
          _has_framed_angle = false;
        }
      }
      _pre_cycle_count = point.cycle_count;

      if (_has_framed_cycle_count && !_enable_time_windows) {
        _pointCloudPtr->height = 1;
        _pointCloudPtr->width = _pointCloudPtr->size();

        // 第一个点的时间戳
        if (_stampType == "first_point")
          _pointCloudPtr->header.stamp = _first_stamp;
        else
          _pointCloudPtr->header.stamp = _stamp;

        _pointCloudPtr->header.seq = _curIndex;

        if (!maxAngle) {
          AppendFrameCsvIfEnabled();
          _lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr);
        }
        _callbackdone.store(true);
        _pointCloudPtr->clear();
        onFrame = true; // 帧检测，是否检测到新的一帧的点云
        _has_framed_cycle_count = false;

        _validPointsTimes = 0;

#ifdef __linux__
        if (TestLogOn(TestLog::DecodeTime)) {
          if (auto logger = spdlog::get("tanway")) {
            logger->trace("$decodetimeinframe,{:.4f},{}",
                          _frame_time / 1000.0, _udp_count);
          }
        }
#endif
        _frame_time = 0;
        _udp_count = 0;
      }

      if (_enable_time_windows) {
        uint64_t t_msec =
          (uint64_t)(point.t_sec) * 1000 + point.t_usec / 1000; // 转换为ms
        _now_frame_time = t_msec / _frame_interval;
        if (_last_frame_time == 0) // 应记录雷达运行后第一个包的百毫秒位
        {
          _last_frame_time = _now_frame_time;
        }
        if (_now_frame_time > _last_frame_time || _udp_count > MAX_UDP_COUNT) // 分帧
        {
          if (_udp_count > MAX_UDP_COUNT) {
            ReportException(Exception(ERR_UDP_COUNT,
                                      std::string("Timestamp abnormality caused the system "
                                                  "to detect over ")
                                        + std::to_string(MAX_UDP_COUNT) + std::string(" packets in one frame!"))); // 报故障
          }
          _last_frame_time = _now_frame_time;

          _pointCloudPtr->height = 1;
          _pointCloudPtr->width = _pointCloudPtr->size();

          // 第一个点的时间戳
          if (_stampType == "first_point")
            _pointCloudPtr->header.stamp = _first_stamp;
          else
            _pointCloudPtr->header.stamp = _stamp;

          _pointCloudPtr->header.seq = _curIndex;

          if (!maxAngle) {
            AppendFrameCsvIfEnabled();
            _lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr);
          }
          _udp_count = 0;
          _isFirstFrame = false;
          _callbackdone.store(true);
          _pointCloudPtr->clear();
          onFrame = true; // 帧检测，是否检测到新的一帧的点云
        }
      }

      if (_lidarType == LT_TW360S_16_serialPort_A2 || IsS24BProtocol(_lidarType)) {
        if (point.angle_raw < m_startAngle || point.angle_raw > m_endAngle)
          continue;
      } else if (point.angle < m_startAngle || point.angle > m_endAngle) { // 空包的水平角度=0，所以会被跳过
        continue;
      }
      if (_enable_time_windows && (_now_frame_time < _last_frame_time)) // 防止udp包时间不连续，如果该udp包时间向前跳，则不保留
        continue;

      // 第一个Fov范围内的点的时间戳
      if (_isFirstPoint) {
        uint64_t base_us =
          (uint64_t)(point.t_sec) * 1000 * 1000 + (uint64_t)point.t_usec;
        if (IsTw360LidarType(_lidarType) || _lidarType == LT_TW360S_16_serialPort_A2 || IsS24BProtocol(_lidarType))
          _first_stamp = base_us >= 60 ? base_us - 60 : 0;
        else
          _first_stamp = base_us;
        _isFirstPoint = false;
      }

      // 调整位置：最后一个Fov范围内的点时间戳
      _stamp =
        (uint64_t)(point.t_sec) * 1000 * 1000 + point.t_usec; // 每次更新时间戳，这样当满足组帧条件时，使用的就是最后一个点云的时间戳

      _offset_time = static_cast<double>(_stamp - _first_stamp);
      if (_is_usePointTimeSec)
        _offset_time = _offset_time * 1e-6;

      if (point.distance < _dis_min || point.distance >= _dis_max)
        continue;

      TransXForwardPoint(point);
      RotatePoint(point);
      TranslatePoint(point);

      UserPoint basic_point;
      setX(basic_point, static_cast<float>(point.x));
      setY(basic_point, static_cast<float>(point.y));
      setZ(basic_point, static_cast<float>(point.z));
      setIntensity(basic_point, static_cast<float>(point.intensity));
      setChannel(basic_point, point.channel);
      setT_time(basic_point, _offset_time);
      setConfidence(basic_point, point.confidence);

      setDistance(basic_point, static_cast<float>(point.distance));
      setAngle(basic_point, static_cast<float>(point.angle));
      setPulse(basic_point, static_cast<float>(point.pulse));
      setEcho(basic_point, point.echo);
      setMirror(basic_point, point.mirror);
      setLeftRight(basic_point, point.left_right);
      setBlock(basic_point, point.block);
      setT_sec(basic_point, point.t_sec);
      setT_usec(basic_point, point.t_usec);
      setAPDTemp(basic_point, point.apd_temp);
      setPulseCodeInterval(basic_point, point.pulseCodeInterval);
      setDistanceUpEdge(basic_point, point.distance_up_edge);
      setDistanceDownEdge(basic_point, point.distance_down_edge);
      setPeak(basic_point, point.peak);
      setLidar_id(basic_point, _lidarInfo.lidarID);

#ifdef __linux__
      if (TestLogOn(TestLog::XyzAll)) {
        if (auto logger = spdlog::get("tanway")) {
          logger->trace("$xyzall,{},{},{},{},{},{},{},{},{},{},{},{},{}",
                        point.x, point.y, point.z, point.intensity,
                        point.distance, point.channel, point.angle, point.pulse,
                        point.echo, point.mirror, point.left_right, point.t_sec,
                        point.t_usec);
        }
      }
#endif

      _pointCloudPtr->push_back(std::move(basic_point));
    }
    auto end_time = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
                      end_time - start_time)
                      .count();
    _frame_time += duration;
  }

  return onFrame;
}

bool LidarDevice::PublishOnlineSerialPoints(TWPointCloud::Points &points,
                                             bool packetEnd, uint64_t frameIndex,
                                             bool framed) {
  // 双路：合并器已经决定本包属哪一帧、是不是帧尾。包号回绕的结果不参与出帧。
  if (_serialOutputProtocol == SerialOutputProtocol::Mixed) {
    _period_count_now_frame = static_cast<int>(frameIndex);
    PointCloudCallback(points, framed, frameIndex);
    return framed;
  }
  PointCloudCallback(points, packetEnd, frameIndex);
  return packetEnd;
}

void LidarDevice::PointCloudCallback(TWPointCloud::Points &points,
                                     bool callback, uint64_t frameIndex) {
  if (_isLidarReady) {
    if (_lidarAlgo)
      _lidarAlgo->Process(points);
    if (_needClearPointCloud) {
      _needClearPointCloud = false;
      if (_pointCloudPtr->points.size() != 0) {
        _pointCloudPtr->clear();
        _isFirstPoint = true;
      }
    }
    _udp_count++;

    int pointSize = points.size();
    bool isPointInValid = false;

    // 检测一帧内的udp包数量是否超过理论最大值+5
    // std::cout<<"_packets_per_frame_in_theory:"<<_packets_per_frame_in_theory<<std::endl;
    int max_udp_count = _packets_per_frame_in_theory + 5;
    // if (_udp_count % max_udp_count == 0) {
    //   std::ostringstream oss;
    //   oss << "Too many UDP packets in one frame: " << _udp_count
    //       << ", which exceeds the maximum allowed: " << max_udp_count;
    //   std::string info_msg = oss.str();
    //   ReportException(Exception(ERR_UDP_COUNT_OVERFLOW, info_msg));
    //   CheckAndSetExceptionFlag();
    // }

    for (int i = 0; i < pointSize; i++) {
      TWPoint &point = points[i];

      if (_lidarType == LT_TW360S_16_serialPort_A2 || IsS24BProtocol(_lidarType)) {
        if (point.angle_raw < m_startAngle || point.angle_raw > m_endAngle)
          continue;
      } else if (point.angle < m_startAngle || point.angle > m_endAngle) {
        continue;
      }

      if (_isFirstPoint) {
        uint64_t base_us =
          (uint64_t)(point.t_sec) * 1000 * 1000 + (uint64_t)point.t_usec;
        if (IsTw360LidarType(_lidarType) || _lidarType == LT_TW360S_16_serialPort_A2 || IsS24BProtocol(_lidarType))
          _first_stamp = base_us >= 60 ? base_us - 60 : 0;
        else
          _first_stamp = base_us;
        _isFirstPoint = false;
      }
      // 调整位置：最后一个Fov范围内的点时间戳
      _stamp = (uint64_t)(point.t_sec) * 1000 * 1000 + point.t_usec; // 每次更新时间戳，这样当满足组帧条件时，使用的就是最后一个点云的时间戳

      _offset_time = static_cast<double>(_stamp - _first_stamp);
      if (_is_usePointTimeSec)
        _offset_time = _offset_time * 1e-6;

      if (point.distance < _dis_min || point.distance >= _dis_max) {
        isPointInValid = true;
        continue;
      }

      TransXForwardPoint(point);
      RotatePoint(point);
      TranslatePoint(point);

      UserPoint basic_point;
      setX(basic_point, static_cast<float>(point.x));
      setY(basic_point, static_cast<float>(point.y));
      setZ(basic_point, static_cast<float>(point.z));
      setIntensity(basic_point, static_cast<float>(point.intensity));
      setChannel(basic_point, point.channel);
      setT_time(basic_point, _offset_time);
      setConfidence(basic_point, point.confidence);

      setDistance(basic_point, static_cast<float>(point.distance));
      setAngle(basic_point, static_cast<float>(point.angle));
      setPulse(basic_point, static_cast<float>(point.pulse));
      setEcho(basic_point, point.echo);
      setMirror(basic_point, point.mirror);
      setLeftRight(basic_point, point.left_right);
      setBlock(basic_point, point.block);
      setT_sec(basic_point, point.t_sec);
      setT_usec(basic_point, point.t_usec);
      setAPDTemp(basic_point, point.apd_temp);
      setPulseCodeInterval(basic_point, point.pulseCodeInterval);
      setDistanceUpEdge(basic_point, point.distance_up_edge);
      setDistanceDownEdge(basic_point, point.distance_down_edge);
      setPeak(basic_point, point.peak);
      setDistanceRaw(basic_point, point.distance_raw);
      setLidar_id(basic_point, _lidarInfo.lidarID);

#ifdef __linux__
      if (TestLogOn(TestLog::XyzAll)) {
        if (auto logger = spdlog::get("tanway")) {
          logger->trace("$xyzall,{},{},{},{},{},{},{},{},{},{},{},{},{}",
                        point.x, point.y, point.z, point.intensity,
                        point.distance, point.channel, point.angle, point.pulse,
                        point.echo, point.mirror, point.left_right, point.t_sec,
                        point.t_usec);
        }
      }
#endif

      _pointCloudPtr->push_back(std::move(basic_point));
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    // auto end_time_us =
    // std::chrono::time_point_cast<std::chrono::microseconds>(end_time).time_since_epoch().count();
    // std::cout << "End time (microseconds): " << end_time_us << std::endl;
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
                      end_time - start_time)
                      .count();
    // std::cout<<"duration:"<<duration<<std::endl;
    _frame_time += duration;

    if (callback) {
      _pointCloudPtr->height = 1;
      _pointCloudPtr->width = _pointCloudPtr->size();

      if (_stampType == "first_point")
        _pointCloudPtr->header.stamp = _first_stamp;
      else
        _pointCloudPtr->header.stamp = _stamp;

      _pointCloudPtr->header.seq = frameIndex;

      if (UsesS360DeviceProfile(_lidarType) && _isLidarReady && IsLidarRingProfileLocked()) {
        // 用主机单调时钟统计出帧率：header.stamp 依赖雷达授时/亚秒单位，
        // 异常时会出现 ~0.01Hz 并误报 Frame Rate Fault。
        const auto now = std::chrono::steady_clock::now();
        // 相邻两帧间隔过大（重启/卡顿），作废当前10帧窗口，避免把空白时间算进帧率
        if (_serialPcFrameFirstTpValid && std::chrono::duration<double>(now - _serialPcFrameLastTp).count() > 1.0) {
          _serialPcFrameFirstTpValid = false;
          _serialPcFrameCount = 0;
        }
        if (!_serialPcFrameFirstTpValid) {
          _serialPcFrameFirstTp = now;
          _serialPcFrameCount = 0;
          _serialPcFrameFirstTpValid = true;
        } else if (++_serialPcFrameCount >= 10) {
          const double deltaSec =
            std::chrono::duration<double>(now - _serialPcFrameFirstTp)
              .count();
          if (deltaSec > 1e-6) {
            _serialPcRateHz =
              std::round(static_cast<float>(10.0 / deltaSec) * 100.f) / 100.f;
            _serialPcRateValid = true;
          }
          _serialPcFrameFirstTpValid = false;
          _serialPcFrameCount = 0;
        }
        _serialPcFrameLastTp = now;
      }

#ifdef __linux__
      if (TestLogOn(TestLog::DecodeTime)) {
        if (auto logger = spdlog::get("tanway")) {
          logger->trace("$decodetimeinframe,{:.4f},{}",
                        _frame_time / 1000.0, _udp_count);
        }
      }
#endif

      // 每帧上报PCF帧号，包数，有效点数
      std::ostringstream oss;
      oss << "Frame:" << _period_count_now_frame << ", "
          << "First point time:" << _stamp / 1000000 << "." << std::setw(6)
          << std::setfill('0') << _stamp % 1000000 << " s, "
          << "Packets:" << _udp_count << ", "
          << "Valid Points:" << _pointCloudPtr->size();
      std::string info_msg = oss.str();
      // _lidarObserver->OnException(_lidarInfo,
      //                             Exception(TIPS_FRAME_COUNT_UDP, info_msg));
      // UnifiedLog("TW_INFO", info_msg);
#ifdef __linux__
      if (auto logger = spdlog::get("tanway")) {
        logger->debug("{}", info_msg);
      }
#endif
      AppendFrameCsvIfEnabled();
      // 检测异常
      if (_lidarType == LT_TW360) {
        // 如果点云数量小于理论值的10%(_udp_count*96*0.1),则认为点云数据异常
        if (_pointCloudPtr->size() < _udp_count * 10) {
          std::ostringstream oss;
          oss << "Valid points too few. Raw points: " << _udp_count * 96
              << ", Valid points: " << _pointCloudPtr->size()
              << ", Valid distance: min: " << _dis_min << ", max: " << _dis_max;
          if (_pointCloudPtr->size() == 0) {
            _isFrameInValid = isPointInValid;
            if (_isFrameInValid && !points.empty()) {
              oss << ". All points are outside the valid distance range. Last "
                     "point distance: "
                  << points.back().distance;
            }
          }
          std::string info_msg = oss.str();
          ReportException(Exception(TIPS_INVALID_POINTCLOUD, info_msg));
          CheckAndSetExceptionFlag();
        }
      }
      if (LT_TW360 == _lidarInfo.lidarType && !_tw360_subframe_split)
        ReportFrameExceptions(); // 整帧包数检查不适用于 100Hz 子帧

      _frame_time = 0;
      _udp_count = 0;
      _period_count_last_frame = _period_count_now_frame;
      _isFirstPoint = true;
      _lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr);
      _isFirstFrame = false;
      _pointCloudPtr->clear();
      _callbackdone.store(true);
    }
  } else {
    // seek 已将 _callbackdone 置 false，未 ready 时也必须释放，否则回放线程死等
    if (callback)
      _callbackdone.store(true);
    if (_cur_udp_count == 1)
      ReportException(Exception(
        TIPS_MISSING_DIF_DATA,
        "First frame missing DIF data (normal during initialization). "
        "PointCloud callback will start after DIF is received."));
  }
}

void LidarDevice::PointCloudCallback(bool callback, uint64_t frameIndex) {
  if (callback && _isLidarReady) {
    _pointCloudPtr->height = 1;
    _pointCloudPtr->width = _pointCloudPtr->size();

    if (_stampType == "first_point")
      _pointCloudPtr->header.stamp = _first_stamp;
    else
      _pointCloudPtr->header.stamp = _stamp;

    _pointCloudPtr->header.seq = frameIndex;

    AppendFrameCsvIfEnabled();
    _lidarObserver->OnPointCloud(_lidarInfo, *_pointCloudPtr);
    _pointCloudPtr->clear();
    _callbackdone.store(true);
  } else if (callback) {
    _callbackdone.store(true);
  }
}

bool LidarDevice::SeekNextValidPacketOffset(std::ifstream &inStream) {
  const uint8_t syncBytes[4] = {0x77, 0x88, 0x99, 0xaa};
  uint8_t c;
  int curIndex = 0;
  bool find = false;

  while (_run || _parsing) {
    if (inStream.read((char *)&c, sizeof(uint8_t)).gcount() != sizeof(uint8_t))
      break;

    if (c == syncBytes[curIndex++]) {
      if (curIndex == 4) {
        find = true;
        break;
      }
    } else {
      curIndex = 0;
      if (c == syncBytes[curIndex])
        curIndex++;
    }
  }

  return find;
}

bool LidarDevice::IsValidFrame(const char frame[], int length) {
  if (length < 4)
    return false;
  if (_lidarType == LT_Scope128 || _lidarType == LT_Scope256 || _lidarType == LT_Scope256_SmallBlind || _lidarType == LT_Scope128H || _lidarType == LT_TempoA4 || _lidarType == LT_Tensor48 || _lidarType == LT_Duetto || _lidarType == LT_Scope128S || _lidarType == LT_ScopeX) {
    if ((int)(frame[length - 1] & 0xFF) != 0xaa || (int)(frame[length - 2] & 0xFF) != 0x99 || (int)(frame[length - 3] & 0xFF) != 0x88 || (int)(frame[length - 4] & 0xFF) != 0x77)
      return false;
  }
  if (_lidarType == LT_TW360S_24_ETH) {
    if (length < static_cast<int>(SERIAL_DATA_HEADER_SIZE))
      return false;
    const auto *data = reinterpret_cast<const uint8_t *>(frame);
    if (data[0] != SERIAL_DATA_MAGIC_0 || data[1] != SERIAL_DATA_MAGIC_1)
      return false;
    const uint8_t pkgType = data[14];
    const size_t len = static_cast<size_t>(length);
    if (pkgType == SERIAL_PACKET_TYPE_DIF &&
        len != SERIAL_DIF_FRAME_SIZE && len != S24_ETH_DIF_FRAME_SIZE)
      return false;
    const bool crcOk = VerifySerialPointCloudCrc(data, len);
    // 点云只认包尾 CRC。DIF/IMU 与串口组包相同，CRC 或固定尾 CC CC 均可。
    if (pkgType == SERIAL_PACKET_TYPE_POINT_CLOUD)
      return crcOk;
    if (pkgType == SERIAL_PACKET_TYPE_IMU || pkgType == SERIAL_PACKET_TYPE_DIF)
      return crcOk || VerifySerialImuDifTail(data, len);
    return false;
  }

  return true;
}

bool LidarDevice::IsBackPoint(const TWPoint &point) {
  if (point.left_right) {
    if ((point.angle >= m_positive_back_startAngle) && (point.angle <= m_positive_back_endAngle))
      return true;
  } else {
    if ((point.angle >= m_negtive_back_startAngle) && (point.angle <= m_negtive_back_endAngle))
      return true;
  }

  return false;
}

void LidarDevice::UseDecodeTensor16(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  for (int blocks_num = 0; blocks_num < 20; blocks_num++) {
    int offset = blocks_num * 72;

    unsigned int HextoAngle =
      FourHexToInt(udpData[offset + 64], udpData[offset + 65],
                   udpData[offset + 66], udpData[offset + 67]);
    double horizontalAngle = HextoAngle * 0.00001;

    unsigned char hexBlockMicrosecond = udpData[offset + 68];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x7F;
    unsigned int blockMicrosecond =
      FourHexToInt(hexBlockMicrosecond, udpData[offset + 69],
                   udpData[offset + 70], udpData[offset + 71]);

    unsigned char hexMirror = udpData[offset + 68];
    hexMirror = hexMirror >> 7;
    unsigned short mirror = hexMirror;

    for (int seq = 0; seq < 16; seq++) {
      unsigned short hexL = TwoHextoInt(udpData[offset + seq * 4 + 0],
                                        udpData[offset + seq * 4 + 1]);
      unsigned short hexPulse = TwoHextoInt(udpData[offset + seq * 4 + 2],
                                            udpData[offset + seq * 4 + 3]);

      double L = hexL * m_calSimple;
      int intensity =
        (hexPulse * m_calPulse) / TensorPulseMapValue * 255.0 + 0.5;
      intensity = intensity > 255 ? 255 : intensity;

      double cos_hA = cos(horizontalAngle * m_calRA);
      double sin_hA = sin(horizontalAngle * m_calRA);
      double vA = m_verticalChannelsAngle_Tensor16[seq];
      double cos_vA_RA = cos(vA * m_calRA);

      TWPoint basic_point;
      basic_point.x = L * cos_vA_RA * cos_hA;
      basic_point.y = L * cos_vA_RA * sin_hA;
      basic_point.z = L * sin(vA * m_calRA);

      basic_point.intensity = intensity;
      basic_point.distance = L;
      basic_point.channel = seq + 1;
      basic_point.angle = horizontalAngle;
      basic_point.pulse = hexPulse * m_calPulse;
      basic_point.mirror = mirror;
      basic_point.echo = 1;
      if (_is_lidar_time) {
        basic_point.t_sec = 0;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      points.push_back(std::move(basic_point));
    }
  }
}

void LidarDevice::UseDecodeTensor32(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  for (int blocks_num = 0; blocks_num < 20; blocks_num++) {
    int offset = blocks_num * 72;

    unsigned int HextoAngle =
      FourHexToInt(udpData[offset + 64], udpData[offset + 65],
                   udpData[offset + 66], udpData[offset + 67]);
    double horizontalAngle = HextoAngle * 0.00001;

    unsigned char hexBlockMicrosecond = udpData[offset + 68];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x7F;
    unsigned int blockMicrosecond =
      FourHexToInt(hexBlockMicrosecond, udpData[offset + 69],
                   udpData[offset + 70], udpData[offset + 71]);

    unsigned char hexMirror = udpData[offset + 68];
    hexMirror = hexMirror >> 7;
    unsigned short mirror = hexMirror;

    horizontalAngle += m_MirrorHorAngleOffset[mirror];

    double hA = 0.5 * horizontalAngle * m_calRA;
    double hA_sin = sin(hA);
    double hA_cos = cos(hA);

    if (m_skewing_tsp_Angle_Correct[mirror] != (m_skewing_tsp_Angle[mirror] + m_MirrorVerAngleOffset[mirror])) {
      m_skewing_tsp_Angle_Correct[mirror] =
        m_skewing_tsp_Angle[mirror] + m_MirrorVerAngleOffset[mirror];

      m_skewing_cos_tsp[mirror] =
        cos(m_skewing_tsp_Angle_Correct[mirror] * m_calRA);

      m_skewing_sin_tsp[mirror] =
        sin(m_skewing_tsp_Angle_Correct[mirror] * m_calRA);
    }

    double x_cal_1 = 2.0 * m_skewing_cos_tsp[mirror] * m_skewing_cos_tsp[mirror] * hA_cos * hA_cos - 1;
    double x_cal_2 =
      2.0 * m_skewing_sin_tsp[mirror] * m_skewing_cos_tsp[mirror] * hA_cos;

    double y_cal_1 = m_skewing_cos_tsp[mirror] * m_skewing_cos_tsp[mirror] * 2.0 * hA_sin * hA_cos;
    double y_cal_2 =
      2.0 * m_skewing_sin_tsp[mirror] * m_skewing_cos_tsp[mirror] * hA_sin;

    double z_cal_1 =
      2.0 * m_skewing_sin_tsp[mirror] * m_skewing_cos_tsp[mirror] * hA_cos;
    double z_cal_2 =
      2.0 * m_skewing_sin_tsp[mirror] * m_skewing_sin_tsp[mirror] - 1;

    for (int seq = 0; seq < 16; seq++) {
      unsigned short hexL = TwoHextoInt(udpData[offset + seq * 4 + 0],
                                        udpData[offset + seq * 4 + 1]);
      unsigned short hexPulse = TwoHextoInt(udpData[offset + seq * 4 + 2],
                                            udpData[offset + seq * 4 + 3]);

      double L = hexL * m_calSimple;
      double pulse = hexPulse * m_calPulse;
      int intensity = pulse / TensorPulseMapValue * 255.0 + 0.5;
      intensity = intensity > 255 ? 255 : intensity;

      double cos_vA_RA = m_verticalChannelAngle16_cos_vA_RA[seq];
      double sin_vA_RA = m_verticalChannelAngle16_sin_vA_RA[seq];

      if (_echoNum & Echo1) {
        TWPoint basic_point;
        basic_point.x = L * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        basic_point.y = L * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        basic_point.z = -L * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);

        basic_point.distance = L;
        basic_point.channel = seq + 1;
        basic_point.angle = horizontalAngle;
        basic_point.pulse = pulse;
        basic_point.intensity = intensity;
        basic_point.mirror = mirror;
        basic_point.echo = 1;
        if (_is_lidar_time) {
          basic_point.t_sec = 0;
          basic_point.t_usec = blockMicrosecond;
        } else {
          basic_point.t_sec = *sec;
          basic_point.t_usec = *usec;
        }

        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeScope192(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  double horizontalAngle = 0;
  // face id
  unsigned short mirror = 0;
  double x_cal_1 = 0.0;
  double x_cal_2 = 0.0;
  double y_cal_1 = 0.0;
  double y_cal_2 = 0.0;
  double z_cal_1 = 0.0;
  double z_cal_2 = 0.0;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 140;
    if (0 == blocks_num || 4 == blocks_num) {
      // horizontal angle index: 128-131
      int HextoAngle =
        FourHexToInt(udpData[offset + 128], udpData[offset + 129],
                     udpData[offset + 130], udpData[offset + 131]);
      horizontalAngle = HextoAngle * 0.00001;

      unsigned char hexMirror = udpData[offset + 136];
      hexMirror = hexMirror << 2;
      mirror = hexMirror >> 6;

      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      double hA = 0.5 * (horizontalAngle + 10.0) * m_calRA;
      double hA_sin = sin(hA);
      double hA_cos = cos(hA);

      double offsetAngle = 0;
      unsigned char hexACount = udpData[offset + 136];
      hexACount = hexACount << 4;
      unsigned short uACount = hexACount >> 4;
      offsetAngle = uACount * 0.04 - 0.3;

      // calculate
      if (mirror < 3 && fabs(m_skewing_scope_Angle_Correct[mirror] - (m_skewing_scope_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror])) > 0.001) {
        m_skewing_scope_Angle_Correct[mirror] = m_skewing_scope_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror];
        m_skewing_sin_scope[mirror] =
          sin(-1.0 * m_skewing_scope_Angle_Correct[mirror] * m_calRA);
        m_skewing_cos_scope[mirror] =
          cos(-1.0 * m_skewing_scope_Angle_Correct[mirror] * m_calRA);
      }

      x_cal_1 = 2.0 * m_skewing_cos_scope[mirror] * m_skewing_cos_scope[mirror] * hA_cos * hA_cos - 1;
      x_cal_2 = 2.0 * m_skewing_sin_scope[mirror] * m_skewing_cos_scope[mirror] * hA_cos;

      y_cal_1 = 2.0 * m_skewing_cos_scope[mirror] * m_skewing_cos_scope[mirror] * hA_sin * hA_cos;
      y_cal_2 = 2.0 * m_skewing_sin_scope[mirror] * m_skewing_cos_scope[mirror] * hA_sin;

      z_cal_1 = 2.0 * m_skewing_sin_scope[mirror] * m_skewing_cos_scope[mirror] * hA_cos;
      z_cal_2 =
        2.0 * m_skewing_sin_scope[mirror] * m_skewing_sin_scope[mirror] - 1;
    }

    unsigned int blockSecond =
      FourHexToInt(udpData[offset + 132], udpData[offset + 133],
                   udpData[offset + 134], udpData[offset + 135]);
    unsigned char hexBlockMicrosecond = udpData[offset + 137];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x0F;
    unsigned int blockMicrosecond =
      FourHexToInt(0x00, hexBlockMicrosecond, udpData[offset + 138],
                   udpData[offset + 139]);

    // separate index
    unsigned char hexSepIndex = udpData[offset + 136];
    unsigned short sepIndex = hexSepIndex >> 6;

    for (int seq = 0; seq < 16; seq++) {
      double hexToInt1 = TwoHextoInt(udpData[offset + seq * 8 + 0],
                                     udpData[offset + seq * 8 + 1]);
      double hexPulse1 = TwoHextoInt(udpData[offset + seq * 8 + 2],
                                     udpData[offset + seq * 8 + 3]);
      double L_1 = hexToInt1 * m_calSimple;
      double pulse_1 = hexPulse1 * m_calPulse;
      int intensity1 = pulse_1 / ScopePulseMapValue * 255.0 + 0.5;
      intensity1 = intensity1 > 255 ? 255 : intensity1;

      double hexToInt2 = TwoHextoInt(udpData[offset + seq * 8 + 4],
                                     udpData[offset + seq * 8 + 5]);
      double hexPulse2 = TwoHextoInt(udpData[offset + seq * 8 + 6],
                                     udpData[offset + seq * 8 + 7]);
      double L_2 = hexToInt2 * m_calSimple;
      double pulse_2 = hexPulse2 * m_calPulse;
      int intensity2 = pulse_2 / ScopePulseMapValue * 255.0 + 0.5;
      intensity2 = intensity2 > 255 ? 255 : intensity2;

      int channel =
        65 - (16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1);

      double cos_vA_RA = m_verticalChannelAngle_Scope64_cos_vA_RA[channel - 1];
      double sin_vA_RA = m_verticalChannelAngle_Scope64_sin_vA_RA[channel - 1];

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        double x_tmp = L_1 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        double y_tmp = L_1 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        double z_tmp = -L_1 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);
        basic_point.x = x_tmp * m_rotate_scope_cos - y_tmp * m_rotate_scope_sin;
        basic_point.y = x_tmp * m_rotate_scope_sin + y_tmp * m_rotate_scope_cos;
        basic_point.z = z_tmp;

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = intensity1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        double x_tmp = L_2 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        double y_tmp = L_2 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        double z_tmp = -L_2 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);
        basic_point.x = x_tmp * m_rotate_scope_cos - y_tmp * m_rotate_scope_sin;
        basic_point.y = x_tmp * m_rotate_scope_sin + y_tmp * m_rotate_scope_cos;
        basic_point.z = z_tmp;

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = intensity2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTempoA1(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  double horizontalAngle = 0;
  // face id
  unsigned short mirror = 0;
  double x_cal_1 = 0.0;
  double x_cal_2 = 0.0;
  double y_cal_1 = 0.0;
  double y_cal_2 = 0.0;
  double z_cal_1 = 0.0;
  double z_cal_2 = 0.0;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 140;
    if (0 == blocks_num || 4 == blocks_num) {
      // horizontal angle index: 128-131
      int HextoAngle =
        FourHexToInt(udpData[offset + 128], udpData[offset + 129],
                     udpData[offset + 130], udpData[offset + 131]);
      horizontalAngle = HextoAngle * 0.00001;

      unsigned char hexMirror = udpData[offset + 136];
      hexMirror = hexMirror << 2;
      mirror = hexMirror >> 6;

      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // offset angle m_skewing_scopeMiniA2_angle
      double offsetAngle = 0;
      unsigned char hexACount = udpData[offset + 136];
      hexACount = hexACount << 4;
      unsigned short uACount = hexACount >> 4;
      offsetAngle = uACount * 0.04 - 0.3;

      // calculate
      if (mirror < 3 && fabs(m_skewing_scopeMiniA2_Angle_Correct[mirror] - (m_skewing_scopeMiniA2_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror])) > 0.001) {
        m_skewing_scopeMiniA2_Angle_Correct[mirror] =
          m_skewing_scopeMiniA2_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror];
        m_skewing_sin_scopeMiniA2_192[mirror] =
          sin(m_skewing_scopeMiniA2_Angle_Correct[mirror] * m_calRA);
        m_skewing_cos_scopeMiniA2_192[mirror] =
          cos(m_skewing_scopeMiniA2_Angle_Correct[mirror] * m_calRA);
      }

      double hA = 0.5 * (horizontalAngle)*m_calRA;
      double hA_sin = sin(hA);
      double hA_cos = cos(hA);

      x_cal_1 = 2.0 * m_skewing_cos_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos * hA_cos - 1;
      x_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos;

      y_cal_1 = 2.0 * m_skewing_cos_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_sin * hA_cos;
      y_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_sin;

      z_cal_1 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos;
      z_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_sin_scopeMiniA2_192[mirror] - 1;
    }

    unsigned int blockSecond =
      FourHexToInt(udpData[offset + 132], udpData[offset + 133],
                   udpData[offset + 134], udpData[offset + 135]);
    unsigned char hexBlockMicrosecond = udpData[offset + 137];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x0F;
    unsigned int blockMicrosecond =
      FourHexToInt(0x00, hexBlockMicrosecond, udpData[offset + 138],
                   udpData[offset + 139]);

    // separate index
    unsigned char hexSepIndex = udpData[offset + 136];
    unsigned short sepIndex = hexSepIndex >> 6;

    for (int seq = 0; seq < 16; seq++) {
      double hexToInt1 = TwoHextoInt(udpData[offset + seq * 8 + 0],
                                     udpData[offset + seq * 8 + 1]);
      double hexPulse1 = TwoHextoInt(udpData[offset + seq * 8 + 2],
                                     udpData[offset + seq * 8 + 3]);
      double L_1 = hexToInt1 * m_calSimple;

      double pulse_1 = hexPulse1 * m_calPulseFPGA;

      double intensity1 = pulse_1 / ScopePulseMapValue * 255.0 + 0.5;
      intensity1 = intensity1 > 255 ? 255 : intensity1;

      double hexToInt2 = TwoHextoInt(udpData[offset + seq * 8 + 4],
                                     udpData[offset + seq * 8 + 5]);
      double hexPulse2 = TwoHextoInt(udpData[offset + seq * 8 + 6],
                                     udpData[offset + seq * 8 + 7]);
      double L_2 = hexToInt2 * m_calSimple;
      double pulse_2 = hexPulse2 * m_calPulse;
      int intensity2 = pulse_2 / ScopePulseMapValue * 255.0 + 0.5;
      intensity2 = intensity2 > 255 ? 255 : intensity2;

      int channel =
        65 - (16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1);

      double cos_vA_RA =
        m_verticalChannelAngle_ScopeMiniA2_cos_vA_RA[channel - 1];
      double sin_vA_RA =
        m_verticalChannelAngle_ScopeMiniA2_sin_vA_RA[channel - 1];

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        basic_point.y = L_1 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        basic_point.z = -L_1 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = intensity1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        basic_point.y = L_2 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        basic_point.z = -L_2 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = intensity2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTempoA2(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  double horizontalAngle = 0;
  // face id
  unsigned short mirror = 0;
  double x_cal_1 = 0.0;
  double x_cal_2 = 0.0;
  double y_cal_1 = 0.0;
  double y_cal_2 = 0.0;
  double z_cal_1 = 0.0;
  double z_cal_2 = 0.0;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 140;
    if (0 == blocks_num || 4 == blocks_num) {
      // horizontal angle index: 128-131
      int HextoAngle =
        FourHexToInt(udpData[offset + 128], udpData[offset + 129],
                     udpData[offset + 130], udpData[offset + 131]);
      horizontalAngle = HextoAngle * 0.00001;

      unsigned char hexMirror = udpData[offset + 136];
      hexMirror = hexMirror << 2;
      mirror = hexMirror >> 6;

      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // offset angle m_skewing_scopeMiniA2_angle
      double offsetAngle = 0;
      unsigned char hexACount = udpData[offset + 136];
      hexACount = hexACount << 4;
      unsigned short uACount = hexACount >> 4;
      offsetAngle = uACount * 0.04 - 0.3;

      // calculate
      if (mirror < 3 && fabs(m_skewing_scopeMiniA2_Angle_Correct[mirror] - (m_skewing_scopeMiniA2_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror])) > 0.001) {
        m_skewing_scopeMiniA2_Angle_Correct[mirror] =
          m_skewing_scopeMiniA2_Angle[mirror] + offsetAngle + m_MirrorVerAngleOffset[mirror];
        m_skewing_sin_scopeMiniA2_192[mirror] =
          sin(-1 * m_skewing_scopeMiniA2_Angle_Correct[mirror] * m_calRA);
        m_skewing_cos_scopeMiniA2_192[mirror] =
          cos(-1 * m_skewing_scopeMiniA2_Angle_Correct[mirror] * m_calRA);
      }

      double hA = 0.5 * (horizontalAngle)*m_calRA;
      double hA_sin = sin(hA);
      double hA_cos = cos(hA);

      x_cal_1 = 2.0 * m_skewing_cos_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos * hA_cos - 1;
      x_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos;

      y_cal_1 = 2.0 * m_skewing_cos_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_sin * hA_cos;
      y_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_sin;

      z_cal_1 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_cos_scopeMiniA2_192[mirror] * hA_cos;
      z_cal_2 = 2.0 * m_skewing_sin_scopeMiniA2_192[mirror] * m_skewing_sin_scopeMiniA2_192[mirror] - 1;
    }

    unsigned int blockSecond =
      FourHexToInt(udpData[offset + 132], udpData[offset + 133],
                   udpData[offset + 134], udpData[offset + 135]);
    unsigned char hexBlockMicrosecond = udpData[offset + 137];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x0F;
    unsigned int blockMicrosecond =
      FourHexToInt(0x00, hexBlockMicrosecond, udpData[offset + 138],
                   udpData[offset + 139]);

    PRE_LOAD_PCAP_FILE_CALCULATE

    // separate index
    unsigned char hexSepIndex = udpData[offset + 136];
    unsigned short sepIndex = hexSepIndex >> 6;

    for (int seq = 0; seq < 16; seq++) {
      double hexToInt1 = TwoHextoInt(udpData[offset + seq * 8 + 0],
                                     udpData[offset + seq * 8 + 1]);
      double hexPulse1 = TwoHextoInt(udpData[offset + seq * 8 + 2],
                                     udpData[offset + seq * 8 + 3]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;
      //      int intensity1 =
      //          (hexPulse1 * m_calPulseFPGA) / ScopePulseMapValue * 255.0
      //          + 0.5;
      //      double pulse_1 = intensity1 > 255 ? 255 : intensity1;
      double pulse_1 = hexPulse1 * m_calPulseFPGA; // 脉宽

      double hexToInt2 = TwoHextoInt(udpData[offset + seq * 8 + 4],
                                     udpData[offset + seq * 8 + 5]);
      double hexPulse2 = TwoHextoInt(udpData[offset + seq * 8 + 6],
                                     udpData[offset + seq * 8 + 7]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;
      //      int intensity2 =
      //          (hexPulse2 * m_calPulseFPGA) / ScopePulseMapValue * 255.0
      //          + 0.5;
      //      double pulse_2 = intensity2 > 255 ? 255 : intensity2;
      double pulse_2 = hexPulse2 * m_calPulseFPGA; // 脉宽

      int channel =
        65 - (16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1);

      double cos_vA_RA =
        m_verticalChannelAngle_ScopeMiniA2_cos_vA_RA[channel - 1];
      double sin_vA_RA =
        m_verticalChannelAngle_ScopeMiniA2_sin_vA_RA[channel - 1];

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        basic_point.y = L_1 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        basic_point.z = -L_1 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = pulseToIntensity(pulse_1);
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (cos_vA_RA * x_cal_1 + sin_vA_RA * x_cal_2);
        basic_point.y = L_2 * (cos_vA_RA * y_cal_1 + sin_vA_RA * y_cal_2);
        basic_point.z = -L_2 * (cos_vA_RA * z_cal_1 + sin_vA_RA * z_cal_2);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = pulseToIntensity(pulse_2);
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTempoA3(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);
  for (int blocks_num = 0; blocks_num < 12; blocks_num++) {
    int offset_block = blocks_num * 100;

    //    unsigned int blockSecond =
    //        FourHexToInt(udpData[offset_block + 132], udpData[offset_block +
    //        133],
    //                     udpData[offset_block + 134], udpData[offset_block +
    //                     135]);
    //    unsigned char hexBlockMicrosecond = udpData[offset_block + 137];
    //    hexBlockMicrosecond = hexBlockMicrosecond & 0x0F;
    //    unsigned int blockMicrosecond =
    //        FourHexToInt(0x00, hexBlockMicrosecond, udpData[offset_block +
    //        138],
    //                     udpData[offset_block + 139]);

    if (0 == blocks_num || 6 == blocks_num) {
      bool checkValue[6 * 6] = {0};
      for (int check_block_num = 0; check_block_num < 6; check_block_num++) {
        unsigned char hexCheck =
          udpData[offset_block + 34 + check_block_num * 100];
        checkValue[check_block_num * 6 + 0] = (bool)(0x20 & hexCheck);
        checkValue[check_block_num * 6 + 1] = (bool)(0x10 & hexCheck);
        checkValue[check_block_num * 6 + 2] = (bool)(0x08 & hexCheck);
        checkValue[check_block_num * 6 + 3] = (bool)(0x04 & hexCheck);
        checkValue[check_block_num * 6 + 4] = (bool)(0x02 & hexCheck);
        checkValue[check_block_num * 6 + 5] = (bool)(0x01 & hexCheck);
      }
      for (int b = 0; b < 6; b++) {
        for (int P = 1; P <= 3; P++) {
          CheckDataInfo info;
          if (0 == b)
            info =
              CheckDataInfo(CHECKCH(P, 10), checkValue[b * 6 + (P - 1) * 2],
                            CHECKCH(P, 24), checkValue[b * 6 + P * 2 - 1]);
          if (1 == b)
            info =
              CheckDataInfo(CHECKCH(P, 11), checkValue[b * 6 + (P - 1) * 2],
                            CHECKCH(P, 24), checkValue[b * 6 + P * 2 - 1]);
          if (2 == b)
            info = CheckDataInfo(CHECKCH(P, 6), checkValue[b * 6 + (P - 1) * 2],
                                 CHECKCH(P, 18), checkValue[b * 6 + P * 2 - 1]);
          if (3 == b)
            info = CheckDataInfo(CHECKCH(P, 7), checkValue[b * 6 + (P - 1) * 2],
                                 CHECKCH(P, 19), checkValue[b * 6 + P * 2 - 1]);
          if (4 == b)
            info = CheckDataInfo(CHECKCH(P, 1), checkValue[b * 6 + (P - 1) * 2],
                                 CHECKCH(P, 14), checkValue[b * 6 + P * 2 - 1]);
          if (5 == b)
            info = CheckDataInfo(CHECKCH(P, 1), checkValue[b * 6 + (P - 1) * 2],
                                 CHECKCH(P, 15), checkValue[b * 6 + P * 2 - 1]);
          m_tempoA3ChannelToCheckIndex[CHECKCH(P, 1 + b) - 1] = info;
          m_tempoA3ChannelToCheckIndex[CHECKCH(P, 7 + b) - 1] = info;
          m_tempoA3ChannelToCheckIndex[CHECKCH(P, 13 + b) - 1] = info;
          m_tempoA3ChannelToCheckIndex[CHECKCH(P, 19 + b) - 1] = info;
        }
      }
    }

    // 强弱标志
    unsigned char hexStrong = udpData[35 + offset_block];
    int nStrong = (int)((hexStrong & 0x08) >> 3);

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    // 转镜俯仰角（δ：参照PDF定义）
    double cos_delta = m_skewing_cos_tempoA3[mirror];
    double sin_delta = m_skewing_sin_tempoA3[mirror];

    for (int seq = 0; seq < 12; seq++) {
      // 水平角度	2Byte 36-37(index)  hexAngle*0.01
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 8],
                                       udpData[37 + offset_block + seq * 8]);
      double horAngle = hexHorAngle * 0.01;
      double horAngleToShow = horAngle;

      // 回波1距离值 2Byte 40-41(index)  hexL1*0.005
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 8],
                                 udpData[39 + offset_block + seq * 8]);
      double L_1 = hexL1 * m_calSimpleFPGA; // 米

      // 回波1强度值 0-255
      unsigned char hexPulse1 = udpData[40 + offset_block + seq * 8];
      double intensity_1 = (double)hexPulse1;
      double pulse_1 = intensity_1 * 0.128;

      // 回波2距离值 2Byte 41-42(index)  hexL1*0.005
      double hexL2 = TwoHextoInt(udpData[41 + offset_block + seq * 8],
                                 udpData[42 + offset_block + seq * 8]);
      double L_2 = hexL2 * m_calSimpleFPGA; // 米

      // 回波2强度值 0-255
      unsigned char hexPulse2 = udpData[43 + offset_block + seq * 8];
      double intensity_2 = (double)hexPulse2;
      double pulse_2 = intensity_2 * 0.128;

      // 单镜面通道号：1-72
      int signalMirrorChannel = blocks_num % 6 * 12 + seq + 1;

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = (horAngle) * 0.5;
      if (signalMirrorChannel >= 1 && signalMirrorChannel <= 24) {
        theta = (horAngle + m_tempoA3RecvAmend[2]) * 0.5;
        horAngleToShow = horAngle + m_tempoA3RecvAmend[2];
      } else if (signalMirrorChannel >= 25 && signalMirrorChannel <= 48) {
        theta = (horAngle + m_tempoA3RecvAmend[1]) * 0.5;
        horAngleToShow = horAngle + m_tempoA3RecvAmend[1];
      } else if (signalMirrorChannel >= 49 && signalMirrorChannel <= 72) {
        theta = (horAngle + m_tempoA3RecvAmend[0]) * 0.5;
        horAngleToShow = horAngle + m_tempoA3RecvAmend[0];
      }

      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      // 每通道对应出射光线与水平方向夹角，仰为正（β：参照PDF定义）
      double cos_beta =
        m_verticalChannelAngle_TempoA3_cos_vA_RA[signalMirrorChannel - 1];
      double sin_beta =
        m_verticalChannelAngle_TempoA3_sin_vA_RA[signalMirrorChannel - 1];

      // 计算过程
      double x_t =
        cos_beta * (2 * cos_delta * cos_delta * cos_theta * cos_theta - 1) - sin_beta * (2 * sin_delta * cos_delta * cos_theta);
      double y_t =
        cos_beta * (2 * cos_delta * cos_delta * cos_theta * sin_theta) - sin_beta * (2 * cos_delta * sin_delta * sin_theta);
      double z_t = cos_beta * (2 * cos_delta * sin_delta * cos_theta) + sin_beta * (1 - 2 * sin_delta * sin_delta);

      TWPoint basic_point;
      basic_point.angle = horAngleToShow;
      basic_point.mirror = mirror;
      basic_point.cycle_count = frame_cycle_cout;

      // echo1
      if (_echoNum & Echo1) {
        //  basic_point.channel = channel;
        basic_point.x = L_1 * x_t;
        basic_point.y = L_1 * y_t;
        basic_point.z = -L_1 * z_t;

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        points.push_back(std::move(basic_point));
      }

      // echo2
      if (_echoNum & Echo2) {
        basic_point.x = L_2 * x_t;
        basic_point.y = L_2 * y_t;
        basic_point.z = -L_2 * z_t;

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        points.push_back(std::move(basic_point));
      }
      //      if (_is_lidar_time) {
      //        basic_point.t_sec = blockSecond;
      //        basic_point.t_usec = blockMicrosecond;
      //      } else {
      //        basic_point.t_sec = *sec;
      //        basic_point.t_usec = *usec;
      //      }
    }
  }
}

void LidarDevice::UseDecodeDuetto(const char *udpData,
                                  TWPointCloud::Points &points,
                                  unsigned int *sec, unsigned int *usec,
                                  float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  double sin_gamma1 = m_rotate_duetto_sinL;
  double cos_gamma1 = m_rotate_duetto_cosL;
  double sin_gamma2 = m_rotate_duetto_sinR;
  double cos_gamma2 = m_rotate_duetto_cosR;

  double nx = duettoPivotVector[0];
  double ny = duettoPivotVector[1];
  double nz = duettoPivotVector[2];

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // L/R
    unsigned char hexLOrR = udpData[35 + offset_block];
    hexLOrR = hexLOrR << 7;
    unsigned short leftOrRight = hexLOrR >> 7; // 0:右；1:左
    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;
    // block
    double hexBlockAngle = TwoHextoInt(udpData[36 + offset_block + 0 * 10],
                                       udpData[37 + offset_block + 0 * 10]);
    double blockAngle = hexBlockAngle * 0.01;
    int block = GetDuettoBlockNumber(blockAngle, mirror, leftOrRight);
    //
    double cos_delta = m_skewing_cos_duetto[mirror];
    double sin_delta = m_skewing_sin_duetto[mirror];

    for (int seq = 0; seq < 16; seq++) {
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;

      horAngle += m_MirrorHorAngleOffset[mirror];

      // x、y、z
      double x_t = 0, y_t = 0, z_t = 0;
      double x_move = 0, y_move = 0, z_move = 0;
      //
      if (1 == leftOrRight) {
        double mp_angle = (210.0 - horAngle) * 0.5 + 240;
        double sin_theta = sin(mp_angle * m_calRA);
        double cos_theta = cos(mp_angle * m_calRA);

        x_move = m_correction_movement_L[0];
        y_move = m_correction_movement_L[1];
        z_move = m_correction_movement_L[2];

        double cos_beta = m_verticalChannelAngle_Duetto16L_cos_vA_RA[seq];
        double sin_beta = m_verticalChannelAngle_Duetto16L_sin_vA_RA[seq];

        double Tr11 = nx * nx * (1 - cos_theta) + cos_theta;
        double Tr12 = nx * ny * (1 - cos_theta) + nz * sin_theta;
        double Tr13 = nx * nz * (1 - cos_theta) - ny * sin_theta;
        double Tr21 = nx * ny * (1 - cos_theta) - nz * sin_theta;
        double Tr22 = ny * ny * (1 - cos_theta) + cos_theta;
        double Tr23 = ny * nz * (1 - cos_theta) + nx * sin_theta;
        double Tr31 = nx * nz * (1 - cos_theta) + ny * sin_theta;
        double Tr32 = ny * nz * (1 - cos_theta) - nx * sin_theta;
        double Tr33 = nz * nz * (1 - cos_theta) + cos_theta;

        double Nx = cos_delta * cos_gamma1 * Tr11 - cos_delta * sin_gamma1 * Tr12 + sin_delta * Tr13;
        double Ny = cos_delta * cos_gamma1 * Tr21 - cos_delta * sin_gamma1 * Tr22 + sin_delta * Tr23;
        double Nz = cos_delta * cos_gamma1 * Tr31 - cos_delta * sin_gamma1 * Tr32 + sin_delta * Tr33;

        x_t = cos_beta * (-cos_gamma1 + 2 * cos_gamma1 * Nx * Nx - 2 * sin_gamma1 * Nx * Ny) - sin_beta * (2 * Nx * Nz);
        y_t = cos_beta * (sin_gamma1 + 2 * cos_gamma1 * Nx * Ny - 2 * sin_gamma1 * Ny * Ny) - sin_beta * (2 * Ny * Nz);
        z_t = cos_beta * (2 * cos_gamma1 * Nx * Nz - 2 * sin_gamma1 * Ny * Nz) + sin_beta * (1 - 2 * Nz * Nz);
      } else {
        double mp_angle = (210.0 - horAngle) * 0.5;
        double sin_theta = sin(mp_angle * m_calRA);
        double cos_theta = cos(mp_angle * m_calRA);

        x_move = m_correction_movement_R[0];
        y_move = m_correction_movement_R[1];
        z_move = m_correction_movement_R[2];

        double cos_beta = m_verticalChannelAngle_Duetto16R_cos_vA_RA[seq];
        double sin_beta = m_verticalChannelAngle_Duetto16R_sin_vA_RA[seq];

        double Tr11 = nx * nx * (1 - cos_theta) + cos_theta;
        double Tr12 = nx * ny * (1 - cos_theta) + nz * sin_theta;
        double Tr13 = nx * nz * (1 - cos_theta) - ny * sin_theta;
        double Tr21 = nx * ny * (1 - cos_theta) - nz * sin_theta;
        double Tr22 = ny * ny * (1 - cos_theta) + cos_theta;
        double Tr23 = ny * nz * (1 - cos_theta) + nx * sin_theta;
        double Tr31 = nx * nz * (1 - cos_theta) + ny * sin_theta;
        double Tr32 = ny * nz * (1 - cos_theta) - nx * sin_theta;
        double Tr33 = nz * nz * (1 - cos_theta) + cos_theta;

        double Nx = cos_delta * cos_gamma2 * Tr11 + cos_delta * sin_gamma2 * Tr12 - sin_delta * Tr13;
        double Ny = cos_delta * cos_gamma2 * Tr21 + cos_delta * sin_gamma2 * Tr22 - sin_delta * Tr23;
        double Nz = cos_delta * cos_gamma2 * Tr31 + cos_delta * sin_gamma2 * Tr32 - sin_delta * Tr33;

        x_t = cos_beta * (cos_gamma2 - 2 * cos_gamma2 * Nx * Nx - 2 * sin_gamma2 * Nx * Ny) - sin_beta * (2 * Nx * Nz);
        y_t = cos_beta * (sin_gamma2 - 2 * cos_gamma2 * Nx * Ny - 2 * sin_gamma2 * Ny * Ny) - sin_beta * (2 * Ny * Nz);
        z_t =
          -cos_beta * (2 * cos_gamma2 * Nx * Nz + 2 * sin_gamma2 * Ny * Nz) + sin_beta * (1 - 2 * Nz * Nz);
      }

      double hexL1 = TwoHextoInt(udpData[40 + offset_block + seq * 10],
                                 udpData[41 + offset_block + seq * 10]);
      double L_1 = hexL1 * 0.005;
      unsigned char hexChar1 = udpData[42 + offset_block + seq * 10];
      unsigned short hexPulse1 = hexChar1;
      double pulse_1 = hexPulse1;

      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 10],
                                 udpData[44 + offset_block + seq * 10]);
      double L_2 = hexL2 * 0.005; //
      unsigned char hexChar2 = udpData[45 + offset_block + seq * 10];
      unsigned short hexPulse2 = hexChar2;
      double pulse_2 = hexPulse2;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = leftOrRight;
      basic_point.channel =
        48 * leftOrRight + (abs(mirror - 2) * 16 + (16 - seq));
      basic_point.block = block;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * x_t + x_move;
        basic_point.y = L_1 * y_t + y_move;
        basic_point.z = L_1 * z_t + z_move;
        basic_point.distance = L_1;

        double intensityNormalize =
          ((0 == leftOrRight) ? m_intensityNormalizeR : m_intensityNormalizeL);
        basic_point.intensity = pulse_1 * 0.125 / intensityNormalize * 128;
        basic_point.pulse = pulse_1 * 0.125;

        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * x_t + x_move;
        basic_point.y = L_2 * y_t + y_move;
        basic_point.z = L_2 * z_t + z_move;

        basic_point.distance = L_2;
        double intensityNormalize =
          ((0 == leftOrRight) ? m_intensityNormalizeR : m_intensityNormalizeL);
        basic_point.intensity = pulse_2 * 0.125 / intensityNormalize * 128;
        basic_point.pulse = pulse_2 * 0.125;
        basic_point.echo = 2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTensor48(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    double cos_delta = m_skewing_cos_tsp48[mirror];
    double sin_delta = m_skewing_sin_tsp48[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[40 + offset_block + seq * 10],
                                 udpData[41 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[42 + offset_block + seq * 10];
      double intensity_1 = hexIntensity1;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 10],
                                 udpData[44 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 10];
      double intensity_2 = hexIntensity2;

      // 转镜法线转过的角度 θ =  (720 - φ) / 2
      double theta = (720 - horAngle) * 0.5;
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_TSP48_cos_vA_RA[seq];
      double sin_beta = m_verticalChannelAngle_TSP48_sin_vA_RA[seq];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = 1;
      basic_point.channel = mirror * 16 + seq + 1;

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算笛卡尔坐标X,Y,Z
      // echo 1
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.pulse = intensity_1 * 0.128;
        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      // echo 2
      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        basic_point.pulse = intensity_2 * 0.128;
        basic_point.echo = 2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTensor48_2(const char *udpData,
                                      TWPointCloud::Points &points,
                                      unsigned int *sec, unsigned int *usec,
                                      float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    double cos_delta = m_skewing_cos_tsp48[mirror];
    double sin_delta = m_skewing_sin_tsp48[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 38-39
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 10],
                                 udpData[39 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexChar1 = udpData[40 + offset_block + seq * 10];
      double intensity_1 = ((double)hexChar1);

      double confidence1 = udpData[41 + offset_block + seq * 10];

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[42 + offset_block + seq * 10],
                                 udpData[43 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexChar2 = udpData[44 + offset_block + seq * 10];
      double intensity_2 = ((double)hexChar2);

      double confidence2 = udpData[45 + offset_block + seq * 10];

      // 转镜法线转过的角度 θ =  (720 - φ) / 2
      double theta = (720 - horAngle) * 0.5;
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_TSP48_cos_vA_RA[seq];
      double sin_beta = m_verticalChannelAngle_TSP48_sin_vA_RA[seq];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = 1;
      basic_point.channel = mirror * 16 + seq + 1;

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }
      // 计算笛卡尔坐标X,Y,Z
      // echo 1
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      // echo 2
      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTensor48Calib(const char *udpData,
                                         TWPointCloud::Points &points,
                                         unsigned int *sec, unsigned int *usec,
                                         float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset_block = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    double cos_delta = m_skewing_cos_tsp48[mirror];
    double sin_delta = m_skewing_sin_tsp48[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 12],
                                       udpData[37 + offset_block + seq * 12]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 12],
                                 udpData[39 + offset_block + seq * 12]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexChar1 = udpData[40 + offset_block + seq * 12];
      double intensity_1 = ((double)hexChar1);
      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset_block + seq * 12],
                           udpData[42 + offset_block + seq * 12])
        * 0.032;

      double confidence1 = udpData[42 + offset_block + seq * 12] & 1;

      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 12],
                                 udpData[44 + offset_block + seq * 12]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexChar2 = udpData[45 + offset_block + seq * 12];
      double intensity_2 = ((double)hexChar2);
      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset_block + seq * 12],
                           udpData[47 + offset_block + seq * 12])
        * 0.032;

      double confidence2 = udpData[46 + offset_block + seq * 12] & 1;

      // 转镜法线转过的角度 θ =  (720 - φ) / 2
      double theta = (720 - horAngle) * 0.5;
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_TSP48_cos_vA_RA[seq];
      double sin_beta = m_verticalChannelAngle_TSP48_sin_vA_RA[seq];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = 1;
      basic_point.channel = mirror * 16 + seq + 1;

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }
      // 计算笛卡尔坐标X,Y,Z
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.pulse = pulse_1;
        basic_point.confidence = confidence1;
        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        basic_point.pulse = pulse_2;
        basic_point.confidence = confidence2;
        basic_point.echo = 2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTensor48Depth(const char *udpData,
                                         TWPointCloud::Points &points,
                                         unsigned int *sec, unsigned int *usec,
                                         float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 116;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // L/R
    unsigned char hexLOrR = udpData[35 + offset_block];
    hexLOrR = hexLOrR << 7;
    unsigned short leftOrRight = hexLOrR >> 7; // 0:right；1:left

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    for (int seq = 0; seq < 16; seq++) {
      // U
      double hexU = TwoHextoInt(udpData[36 + offset_block + seq * 7],
                                udpData[37 + offset_block + seq * 7]);
      double dU = hexU /** 0.01*/; //

      // V
      double hexV = TwoHextoInt(udpData[38 + offset_block + seq * 7],
                                udpData[39 + offset_block + seq * 7]);
      double dV = hexV /** 0.01*/; //

      // Z
      double hexZ = TwoHextoInt(udpData[40 + offset_block + seq * 7],
                                udpData[41 + offset_block + seq * 7]);
      double dZ = hexZ * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexChar = udpData[42 + offset_block + seq * 7];
      unsigned short hexPulse = hexChar;
      double pulse = hexPulse;

      TWPoint basic_point;
      // basic_point.angle = 150-0.3333*dU;
      // basic_point.angle_show = 150 - 0.3333*dU;
      basic_point.mirror = mirror;
      basic_point.left_right = leftOrRight;
      basic_point.channel = mirror * 16 + seq + 1;

      basic_point.x = dU;
      basic_point.y = dV;
      basic_point.z = 0;
      basic_point.distance = dZ;
      basic_point.pulse = pulse;
      basic_point.echo = 1;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      points.push_back(std::move(basic_point));
    }
  }
}

bool LidarDevice::UseDecodeScope256(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // L/R
    unsigned char hexLOrR = udpData[35 + offset_block];
    hexLOrR = hexLOrR << 7;
    unsigned short leftOrRight = hexLOrR >> 7;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;

    //
    double cos_delta = m_skewing_cos_scp256[mirror];
    double sin_delta = m_skewing_sin_scp256[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[40 + offset_block + seq * 10],
                                 udpData[41 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[42 + offset_block + seq * 10];
      double intensity_1 = hexIntensity1;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 10],
                                 udpData[44 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 10];
      double intensity_2 = hexIntensity2;

      // 通道计算
      int channel = -1;
      int new_channel = -1; // new channel for point attr in scope128H
      int signal_mirror_seq = -1;

      if (m_decode_for_scope128H) {
        int block_id = blocks_num % 2;
        signal_mirror_seq = (0 == leftOrRight) ? (32 * block_id + seq * 2 + 1) : (32 * block_id + seq * 2);

        if (0 == mirror) {
          channel = (0 == leftOrRight) ? (128 + signal_mirror_seq * 2 + 2) : (signal_mirror_seq * 2 + 2);
          // new channel for point attr in scope128H
          new_channel = (0 == leftOrRight) ? (64 + signal_mirror_seq + 1) : (signal_mirror_seq + 2);
        } else if (1 == mirror) {
          channel = (0 == leftOrRight) ? (128 + signal_mirror_seq * 2 + 1) : (signal_mirror_seq * 2 + 1);
          // new channel for point attr in scope128H
          new_channel = (0 == leftOrRight) ? (64 + signal_mirror_seq) : (signal_mirror_seq + 1);
        }
      } else {
        signal_mirror_seq =
          16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq;

        if (0 == mirror) {
          channel = (0 == leftOrRight) ? (128 + signal_mirror_seq * 2 + 2) : (signal_mirror_seq * 2 + 2);
        } else if (1 == mirror) {
          channel = (0 == leftOrRight) ? (128 + signal_mirror_seq * 2 + 1) : (signal_mirror_seq * 2 + 1);
        }
      }

      // laser1/laser2
      int laser =
        (channel > 128) ? (((channel - 128) >= 1 && (channel - 128) <= 64) ? 2 : 1) : ((channel >= 1 && channel <= 64) ? 1 : 2);

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;
      if (1 == leftOrRight) // 左机芯
      {
        theta = (1 == laser) ? ((720.0 - horAngle) * 0.5 - 3.0) : ((720.0 - horAngle) * 0.5 - 1.0);
      } else // 右机芯
      {
        theta = (1 == laser) ? ((540.0 - horAngle) * 0.5 + 3.0) : ((540.0 - horAngle) * 0.5 + 1.0);
      }

      // v3
      if (m_scope256LaserVersion == 1 && m_scope256PLAngleCorrectFlag == 0) {
        if (1 == leftOrRight) {
          theta = (720.0 - horAngle) * 0.5;
        } else {
          theta = (540.0 - horAngle) * 0.5;
        }
        int index = 0;
        if (signal_mirror_seq >= 16 && signal_mirror_seq < 32) {
          index = 1;
        } else if (signal_mirror_seq >= 32 && signal_mirror_seq < 48) {
          index = 2;
        } else if (signal_mirror_seq >= 48 && signal_mirror_seq < 64) {
          index = 3;
        }

        theta = (1 == leftOrRight) ? (theta + m_Scope256LeftLaserOffset[index]) : (theta + m_Scope256RightLaserOffset[index]);
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;
      // 转镜法线转过的角度（θ）的正弦和余弦
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      if (1 == leftOrRight) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256L_sin_vA_RA[signal_mirror_seq];
        double cos_beta =
          m_verticalChannelAngle_scp256L_cos_vA_RA[signal_mirror_seq];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256L_sin;
        double cos_gamma = m_rotate_scp256L_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;
      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256R_sin_vA_RA[signal_mirror_seq];
        double cos_beta =
          m_verticalChannelAngle_scp256R_cos_vA_RA[signal_mirror_seq];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256R_sin;
        double cos_gamma = m_rotate_scp256R_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = leftOrRight;
      basic_point.channel =
        (m_decode_for_scope128H == true) ? new_channel : channel;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = intensity_1 * 0.128;
        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = intensity_2 * 0.128;
        basic_point.echo = 2;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

void LidarDevice::WallThicknessScope256(char *udpData) {
  int offset_block1;
  int offset_block2;
  int offset_block3;
  int offset_block4;
  int pulseyz = 15;
  float startdistance = 1;
  float ds = 0.05;
  float Pulse_threshold = 2;
  double *bcz = nullptr;

  for (int colunm_num = 0; colunm_num < 2; colunm_num++) {
    int blocks_num = 0;
    if (colunm_num == 1) {
      blocks_num = 4 + blocks_num;
    }
    for (int seq = 0; seq < 16; seq++) {
      offset_block1 = blocks_num * 164;
      offset_block2 = (blocks_num + 1) * 164;
      offset_block3 = (blocks_num + 2) * 164;
      offset_block4 = (blocks_num + 3) * 164;
      double hexL11 = TwoHextoInt(udpData[40 + offset_block1 + seq * 10],
                                  udpData[41 + offset_block1 + seq * 10]);
      double L_11 = hexL11 * m_calSimpleFPGA;
      unsigned char hexIntensity11 = udpData[42 + offset_block1 + seq * 10];
      double pulse_11 = hexIntensity11 * 0.128;
      double hexL21 = TwoHextoInt(udpData[43 + offset_block1 + seq * 10],
                                  udpData[44 + offset_block1 + seq * 10]);
      double L_21 = hexL21 * m_calSimpleFPGA;
      unsigned char hexIntensity21 = udpData[45 + offset_block1 + seq * 10];
      double pulse_21 = hexIntensity21 * 0.128;

      double hexL12 = TwoHextoInt(udpData[40 + offset_block2 + seq * 10],
                                  udpData[41 + offset_block2 + seq * 10]);
      double L_12 = hexL12 * m_calSimpleFPGA;
      unsigned char hexIntensity12 = udpData[42 + offset_block2 + seq * 10];
      double pulse_12 = hexIntensity12 * 0.128;
      double hexL22 = TwoHextoInt(udpData[43 + offset_block2 + seq * 10],
                                  udpData[44 + offset_block2 + seq * 10]);
      double L_22 = hexL22 * m_calSimpleFPGA;
      unsigned char hexIntensity22 = udpData[45 + offset_block2 + seq * 10];
      double pulse_22 = hexIntensity22 * 0.128;

      double hexL13 = TwoHextoInt(udpData[40 + offset_block3 + seq * 10],
                                  udpData[41 + offset_block3 + seq * 10]);
      double L_13 = hexL13 * m_calSimpleFPGA;
      unsigned char hexIntensity13 = udpData[42 + offset_block3 + seq * 10];
      double pulse_13 = hexIntensity13 * 0.128;
      double hexL23 = TwoHextoInt(udpData[43 + offset_block3 + seq * 10],
                                  udpData[44 + offset_block3 + seq * 10]);
      double L_23 = hexL23 * m_calSimpleFPGA;
      unsigned char hexIntensity23 = udpData[45 + offset_block3 + seq * 10];
      double pulse_23 = hexIntensity23 * 0.128;

      double hexL14 = TwoHextoInt(udpData[40 + offset_block4 + seq * 10],
                                  udpData[41 + offset_block4 + seq * 10]);
      double L_14 = hexL14 * m_calSimpleFPGA;
      unsigned char hexIntensity14 = udpData[42 + offset_block4 + seq * 10];
      double pulse_14 = hexIntensity14 * 0.128;
      double hexL24 = TwoHextoInt(udpData[43 + offset_block4 + seq * 10],
                                  udpData[44 + offset_block4 + seq * 10]);
      double L_24 = hexL24 * m_calSimpleFPGA;
      unsigned char hexIntensity24 = udpData[45 + offset_block4 + seq * 10];
      double pulse_24 = hexIntensity24 * 0.128;

      if (seq >= 0 && seq <= 1) {
        bcz = m_1;
      } else if (seq >= 2 && seq <= 3) {
        bcz = m_2;
      } else if (seq >= 4 && seq <= 5) {
        bcz = m_3;
      } else if (seq >= 6 && seq <= 7) {
        bcz = m_4;
      } else if (seq >= 8 && seq <= 9) {
        bcz = m_5;
      } else if (seq >= 10 && seq <= 11) {
        bcz = m_6;
      } else if (seq >= 12 && seq <= 13) {
        bcz = m_7;
      } else if (seq >= 14 && seq <= 15) {
        bcz = m_8;
      }
      if (L_11 > 0 && pulse_11 > pulse_12 && pulse_11 > pulse_13 && pulse_11 > pulse_14 && pulse_11 > pulseyz) {
        if (L_12 > L_11 && pulse_12 > pulse_22) {
          float dc = L_12 - L_11;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_12 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_12 / m_calSimpleFPGA;
            udpData[40 + offset_block2 + seq * 10] = L / 256;
            udpData[41 + offset_block2 + seq * 10] = L % 256;
            udpData[42 + offset_block2 + seq * 10] = 0;
          }
        }
        if (L_13 > L_11 && pulse_13 > pulse_23) {
          float dc = L_13 - L_11;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_13 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_13 / m_calSimpleFPGA;
            udpData[40 + offset_block3 + seq * 10] = L / 256;
            udpData[41 + offset_block3 + seq * 10] = L % 256;
            udpData[42 + offset_block3 + seq * 10] = 0;
          }
        }
        if (L_14 > L_11 && pulse_14 > pulse_24) {
          float dc = L_14 - L_11;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_14 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_14 / m_calSimpleFPGA;
            udpData[40 + offset_block4 + seq * 10] = L / 256;
            udpData[41 + offset_block4 + seq * 10] = L % 256;
            udpData[42 + offset_block4 + seq * 10] = 0;
          }
        }
        if (L_22 > L_11 && pulse_22 > pulse_12 * Pulse_threshold) {
          float dc = L_22 - L_11;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_22 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_22 / m_calSimpleFPGA;
              udpData[43 + offset_block2 + seq * 10] = L / 256;
              udpData[44 + offset_block2 + seq * 10] = L % 256;
              udpData[45 + offset_block2 + seq * 10] = 0;
            }
          }
        }
        if (L_23 > L_11 && pulse_23 > pulse_13 * Pulse_threshold) {
          float dc = L_23 - L_11;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_23 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_23 / m_calSimpleFPGA;
              udpData[43 + offset_block3 + seq * 10] = L / 256;
              udpData[44 + offset_block3 + seq * 10] = L % 256;
              udpData[45 + offset_block3 + seq * 10] = 0;
            }
          }
        }
        if (L_24 > L_11 && pulse_24 > pulse_14 * Pulse_threshold) {
          float dc = L_24 - L_11;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_24 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_24 / m_calSimpleFPGA;
              udpData[43 + offset_block4 + seq * 10] = L / 256;
              udpData[44 + offset_block4 + seq * 10] = L % 256;
              udpData[45 + offset_block4 + seq * 10] = 0;
            }
          }
        }
      }
      if (L_12 > 0 && pulse_12 > pulse_11 && pulse_12 > pulse_13 && pulse_12 > pulse_14 && pulse_12 > pulseyz) {
        if (L_11 > L_12 && pulse_11 > pulse_21) {
          float dc = L_11 - L_12;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_11 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_11 / m_calSimpleFPGA;
            udpData[40 + offset_block1 + seq * 10] = L / 256;
            udpData[41 + offset_block1 + seq * 10] = L % 256;
            udpData[42 + offset_block1 + seq * 10] = 0;
          }
        }
        if (L_13 > L_12 && pulse_13 > pulse_23) {
          float dc = L_13 - L_12;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_13 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_13 / m_calSimpleFPGA;
            udpData[40 + offset_block3 + seq * 10] = L / 256;
            udpData[41 + offset_block3 + seq * 10] = L % 256;
            udpData[42 + offset_block3 + seq * 10] = 0;
          }
        }
        if (L_14 > L_12 && pulse_14 > pulse_24) {
          float dc = L_14 - L_12;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_14 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_14 / m_calSimpleFPGA;
            udpData[40 + offset_block4 + seq * 10] = L / 256;
            udpData[41 + offset_block4 + seq * 10] = L % 256;
            udpData[42 + offset_block4 + seq * 10] = 0;
          }
        }
        if (L_21 > L_12 && pulse_21 > pulse_11 * Pulse_threshold) {
          float dc = L_21 - L_12;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_21 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_21 / m_calSimpleFPGA;
              udpData[43 + offset_block1 + seq * 10] = L / 256;
              udpData[44 + offset_block1 + seq * 10] = L % 256;
              udpData[45 + offset_block1 + seq * 10] = 0;
            }
          }
        }
        if (L_23 > L_12 && pulse_23 > pulse_13 * Pulse_threshold) {
          float dc = L_23 - L_12;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_23 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_23 / m_calSimpleFPGA;
              udpData[43 + offset_block3 + seq * 10] = L / 256;
              udpData[44 + offset_block3 + seq * 10] = L % 256;
              udpData[45 + offset_block3 + seq * 10] = 0;
            }
          }
        }
        if (L_24 > L_12 && pulse_24 > pulse_14 * Pulse_threshold) {
          float dc = L_24 - L_12;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_24 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_24 / m_calSimpleFPGA;
              udpData[43 + offset_block4 + seq * 10] = L / 256;
              udpData[44 + offset_block4 + seq * 10] = L % 256;
              udpData[45 + offset_block4 + seq * 10] = 0;
            }
          }
        }
      }
      if (L_13 > 0 && pulse_13 > pulse_11 && pulse_13 > pulse_12 && pulse_13 > pulse_14 && pulse_13 > pulseyz) {
        if (L_11 > L_13 && pulse_11 > pulse_21) {
          float dc = L_11 - L_13;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_11 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_11 / m_calSimpleFPGA;
            udpData[40 + offset_block1 + seq * 10] = L / 256;
            udpData[41 + offset_block1 + seq * 10] = L % 256;
            udpData[42 + offset_block1 + seq * 10] = 0;
          }
        }
        if (L_12 > L_13 && pulse_12 > pulse_22) {
          float dc = L_12 - L_13;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_12 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_12 / m_calSimpleFPGA;
            udpData[40 + offset_block2 + seq * 10] = L / 256;
            udpData[41 + offset_block2 + seq * 10] = L % 256;
            udpData[42 + offset_block2 + seq * 10] = 0;
          }
        }
        if (L_14 > L_13 && pulse_14 > pulse_24) {
          float dc = L_14 - L_13;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_14 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_14 / m_calSimpleFPGA;
            udpData[40 + offset_block4 + seq * 10] = L / 256;
            udpData[41 + offset_block4 + seq * 10] = L % 256;
            udpData[42 + offset_block4 + seq * 10] = 0;
          }
        }
        if (L_21 > L_13 && pulse_21 > pulse_11 * Pulse_threshold) {
          float dc = L_21 - L_13;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_21 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_21 / m_calSimpleFPGA;
              udpData[43 + offset_block1 + seq * 10] = L / 256;
              udpData[44 + offset_block1 + seq * 10] = L % 256;
              udpData[45 + offset_block1 + seq * 10] = 0;
            }
          }
        }
        if (L_22 > L_13 && pulse_22 > pulse_12 * Pulse_threshold) {
          float dc = L_22 - L_13;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_22 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_22 / m_calSimpleFPGA;
              udpData[43 + offset_block2 + seq * 10] = L / 256;
              udpData[44 + offset_block2 + seq * 10] = L % 256;
              udpData[45 + offset_block2 + seq * 10] = 0;
            }
          }
        }
        if (L_24 > L_13 && pulse_24 > pulse_14 * Pulse_threshold) {
          float dc = L_24 - L_13;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_24 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_24 / m_calSimpleFPGA;
              udpData[43 + offset_block4 + seq * 10] = L / 256;
              udpData[44 + offset_block4 + seq * 10] = L % 256;
              udpData[45 + offset_block4 + seq * 10] = 0;
            }
          }
        }
      }
      if (L_14 > 0 && pulse_14 > pulse_11 && pulse_14 > pulse_12 && pulse_14 > pulse_13 && pulse_14 > pulseyz) {
        if (L_11 > L_14 && pulse_11 > pulse_21) {
          float dc = L_11 - L_14;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_11 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_11 / m_calSimpleFPGA;
            udpData[40 + offset_block1 + seq * 10] = L / 256;
            udpData[41 + offset_block1 + seq * 10] = L % 256;
            udpData[42 + offset_block1 + seq * 10] = 0;
          }
        }
        if (L_12 > L_14 && pulse_12 > pulse_22) {
          float dc = L_12 - L_14;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_12 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_12 / m_calSimpleFPGA;
            udpData[40 + offset_block2 + seq * 10] = L / 256;
            udpData[41 + offset_block2 + seq * 10] = L % 256;
            udpData[42 + offset_block2 + seq * 10] = 0;
          }
        }
        if (L_13 > L_14 && pulse_13 > pulse_23) {
          float dc = L_13 - L_14;
          int n = round((dc) / ds);
          float m = round((dc) / ds * 100) / 100;
          if (n <= 18) {
            L_13 -= m_0[n] + (m_0[n + 1] - m_0[n]) * (m - n);
            int L = L_13 / m_calSimpleFPGA;
            udpData[40 + offset_block3 + seq * 10] = L / 256;
            udpData[41 + offset_block3 + seq * 10] = L % 256;
            udpData[42 + offset_block3 + seq * 10] = 0;
          }
        }
        if (L_21 > L_14 && pulse_21 > pulse_11 * Pulse_threshold) {
          float dc = L_21 - L_14;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_21 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_21 / m_calSimpleFPGA;
              udpData[43 + offset_block1 + seq * 10] = L / 256;
              udpData[44 + offset_block1 + seq * 10] = L % 256;
              udpData[45 + offset_block1 + seq * 10] = 0;
            }
          }
        }
        if (L_22 > L_14 && pulse_22 > pulse_12 * Pulse_threshold) {
          float dc = L_22 - L_14;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_22 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_22 / m_calSimpleFPGA;
              udpData[43 + offset_block2 + seq * 10] = L / 256;
              udpData[44 + offset_block2 + seq * 10] = L % 256;
              udpData[45 + offset_block2 + seq * 10] = 0;
            }
          }
        }
        if (L_23 > L_14 && pulse_23 > pulse_13 * Pulse_threshold) {
          float dc = L_23 - L_14;
          if (dc >= startdistance) {
            int n = round((dc - startdistance) / ds);
            float m = round((dc - startdistance) / ds * 100) / 100;
            if (n <= 58) {
              L_23 -= bcz[n] + (bcz[n + 1] - bcz[n]) * (m - n);
              int L = L_23 / m_calSimpleFPGA;
              udpData[43 + offset_block3 + seq * 10] = L / 256;
              udpData[44 + offset_block3 + seq * 10] = L % 256;
              udpData[45 + offset_block3 + seq * 10] = 0;
            }
          }
        }
      }
    }
  }
}

void LidarDevice::UseDecodeScope256Depth(const char *udpData,
                                         TWPointCloud::Points &points,
                                         unsigned int *sec, unsigned int *usec,
                                         float *maxAngle) {
  UseDecodeTensor48Depth(udpData, points, sec, usec, maxAngle);
}

void LidarDevice::UseDecodeFocusB1(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  double horizontalAngle = 0;
  // face id
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;
  double theta;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 140;

    // horizontal angle index: 128-131
    // horizontalAngle表示点云水平角度(φ)
    int HextoAngle = FourHexToInt(udpData[offset + 128], udpData[offset + 129],
                                  udpData[offset + 130], udpData[offset + 131]);
    horizontalAngle = HextoAngle * 0.00001;

    unsigned char hexMirror = udpData[offset + 136];
    hexMirror = hexMirror << 2;
    mirror = hexMirror >> 6;

    horizontalAngle += m_MirrorHorAngleOffset[mirror];

    // offset angle m_skewing_scopeMiniA2_angle
    unsigned char hexACount = udpData[offset + 136];
    hexACount = hexACount << 4;
    unsigned short uACount = hexACount >> 4;

    // calculate
    if (mirror < 3) {
      m_skewing_Focus_Angle_Correct[mirror] =
        uACount * 0.04 - m_skewing_Focus_Angle_Offset[mirror];
      m_skewing_sin_Focus[mirror] = sin((m_skewing_Focus_Angle_Correct[mirror] + m_MirrorVerAngleOffset[mirror]) * m_calRA);
      m_skewing_cos_Focus[mirror] = cos((m_skewing_Focus_Angle_Correct[mirror] + m_MirrorVerAngleOffset[mirror]) * m_calRA);
    }

    unsigned short faceIndex = mirror;

    // 转镜法线转过的角度 θ = φ / 2
    theta = (720 - horizontalAngle) * m_calRA / 2;

    // Nx = cosδcosθ
    // Ny = -cosδsinθ
    // Nz = sinδ
    Nx = m_skewing_cos_Focus[faceIndex] * cos(theta);
    Ny = -m_skewing_cos_Focus[faceIndex] * sin(theta);
    Nz = m_skewing_sin_Focus[faceIndex];

    unsigned int blockSecond =
      FourHexToInt(udpData[offset + 132], udpData[offset + 133],
                   udpData[offset + 134], udpData[offset + 135]);
    unsigned char hexBlockMicrosecond = udpData[offset + 137];
    hexBlockMicrosecond = hexBlockMicrosecond & 0x0F;
    unsigned int blockMicrosecond =
      FourHexToInt(0x00, hexBlockMicrosecond, udpData[offset + 138],
                   udpData[offset + 139]);

    if (_enable_time_windows) {
      bool isFakeUdp = false; // 从udpData读取证明是否为空包

      if (mirror == 3)
        isFakeUdp = true;

      if (isFakeUdp) // 空包就只要时间戳
      {
        TWPoint basic_point;
        if (_is_lidar_time) {
          basic_point.t_sec = blockSecond;
          basic_point.t_usec = blockMicrosecond;
        } else {
          basic_point.t_sec = *sec;
          basic_point.t_usec = *usec;
        }
        points.push_back(std::move(basic_point));
        continue;
      }
    }

    PRE_LOAD_PCAP_FILE_CALCULATE

    for (int seq = 0; seq < 16; seq++) {
      double hexToInt1 = TwoHextoInt(udpData[offset + seq * 8 + 0],
                                     udpData[offset + seq * 8 + 1]);
      double hexPulse1 = TwoHextoInt(udpData[offset + seq * 8 + 2],
                                     udpData[offset + seq * 8 + 3]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;
      // int intensity1 =
      //    (hexPulse1 * m_calPulseFPGA) / ScopePulseMapValue * 255.0 + 0.5;
      // double pulse_1 = intensity1 > 255 ? 255 : intensity1;

      double pulse_1 = hexPulse1 * m_calPulseFPGA;

      double hexToInt2 = TwoHextoInt(udpData[offset + seq * 8 + 4],
                                     udpData[offset + seq * 8 + 5]);
      double hexPulse2 = TwoHextoInt(udpData[offset + seq * 8 + 6],
                                     udpData[offset + seq * 8 + 7]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      double pulse_2 = hexPulse2 * m_calPulseFPGA;

      int channel =
        65 - (16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1);

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_Focus_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_Focus_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 计算笛卡尔坐标X,Y,Z
      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = pulseToIntensity(pulse_1);
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = pulseToIntensity(pulse_2);
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTempoA4(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;

  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    unsigned char hexMirror = udpData[35 + offset];
    hexMirror = hexMirror << 5;
    mirror = hexMirror >> 6;
    unsigned short faceIndex = mirror;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * 10],
                                   udpData[37 + offset + seq * 10]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * 10],
                                     udpData[39 + offset + seq * 10]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * 10];
      double intensity_1 = ((double)hexChar1);

      double confidence1 = udpData[41 + offset + seq * 10];

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[42 + offset + seq * 10],
                                     udpData[43 + offset + seq * 10]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[44 + offset + seq * 10];
      double intensity_2 = ((double)hexChar2);

      double confidence2 = udpData[45 + offset + seq * 10];

      int channel =
        16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1;

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta =
        m_verticalChannelAngle_ScopeMiniA2_cos_vA_RA[channel - 1];
      double sin_beta =
        m_verticalChannelAngle_ScopeMiniA2_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 转镜法线转过的角度 θ = φ / 2
      double theta = horizontalAngle * m_calRA / 2;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_tempoA4[faceIndex] * cos(theta);
      Ny = m_skewing_cos_tempoA4[faceIndex] * sin(theta);
      Nz = m_skewing_sin_tempoA4[faceIndex];

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      // 计算笛卡尔坐标X,Y,Z
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeTempoA4Calib(const char *udpData,
                                        TWPointCloud::Points &points,
                                        unsigned int *sec, unsigned int *usec,
                                        float *maxAngle) {
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 196;

    unsigned int frameSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
    double frameMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    int blockFlag = (udpData[35 + offset] & 0xF0) >> 4;

    unsigned char hexMirror = udpData[35 + offset];
    hexMirror = hexMirror << 5;
    mirror = hexMirror >> 6;
    unsigned short faceIndex = mirror;

    // horizontalAngle表示点云水平角度(φ)
    int HextoAngle = TwoHextoInt(udpData[36 + offset], udpData[37 + offset]);
    horizontalAngle = HextoAngle * 0.01;

    PRE_LOAD_PCAP_FILE_CALCULATE

    for (int seq = 0; seq < 16; seq++) {
      // 重新解析每个点的水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * 12],
                                   udpData[37 + offset + seq * 12]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * 12],
                                     udpData[39 + offset + seq * 12]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * 12];
      double intensity_1 = ((double)hexChar1);

      double pulse_1 = OneHexHalfHextoInt(udpData[41 + offset + seq * 12],
                                          udpData[42 + offset + seq * 12])
                       * 0.032;

      double confidence1 = udpData[42 + offset + seq * 12] & 0x01;

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[43 + offset + seq * 12],
                                     udpData[44 + offset + seq * 12]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[45 + offset + seq * 12];
      double intensity_2 = ((double)hexChar2);

      double pulse_2 = OneHexHalfHextoInt(udpData[46 + offset + seq * 12],
                                          udpData[47 + offset + seq * 12])
                       * 0.032;

      double confidence2 = udpData[47 + offset + seq * 12] & 0x01;

      int channel = 16 * blockFlag + seq + 1;

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta =
        m_verticalChannelAngle_ScopeMiniA2_cos_vA_RA[channel - 1];
      double sin_beta =
        m_verticalChannelAngle_ScopeMiniA2_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 转镜法线转过的角度 θ = φ / 2
      double theta = horizontalAngle * m_calRA / 2;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_tempoA4[faceIndex] * cos(theta);
      Ny = m_skewing_cos_tempoA4[faceIndex] * sin(theta);
      Nz = m_skewing_sin_tempoA4[faceIndex];

      // 计算笛卡尔坐标X,Y,Z
      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = intensity_1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = intensity_2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeFocusB2(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;

  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  if (_enable_time_windows) {
    const unsigned char *data =
      reinterpret_cast<const unsigned char *>(udpData); // 避免符号扩展风险
    bool isFakeUdp = false;                             // 从udpData读取证明是否为空包

    if (data[0] == 0xEB && data[1] == 0x90 && data[2] == 0xCB && data[3] == 0x55)
      isFakeUdp = true;

    if (isFakeUdp) // 空包就只要时间戳
    {
      TWPoint basic_point;
      unsigned int blockSecond =
        (frameMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
      unsigned int blockMicrosecond =
        (frameMicrosecond >= 1000000) ? (unsigned int)(frameMicrosecond - 1000000) : (unsigned int)frameMicrosecond;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }
      points.push_back(std::move(basic_point));
      return;
    }
  }

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset = blocks_num * 164;

    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    // ptp
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    unsigned char hexMirror = udpData[35 + offset];
    hexMirror = hexMirror << 5;
    mirror = hexMirror >> 6;
    unsigned short faceIndex = mirror;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * 10],
                                   udpData[37 + offset + seq * 10]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * 10],
                                     udpData[39 + offset + seq * 10]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * 10];
      double intensity_1 = ((double)hexChar1);

      double confidence1 = udpData[41 + offset + seq * 10];

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[42 + offset + seq * 10],
                                     udpData[43 + offset + seq * 10]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[44 + offset + seq * 10];
      double intensity_2 = ((double)hexChar2);

      double confidence2 = udpData[45 + offset + seq * 10];

      int channel =
        16 * (blocks_num >= 4 ? blocks_num - 4 : blocks_num) + seq + 1;

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_FocusB2_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_FocusB2_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 转镜法线转过的角度 θ = φ / 2
      double theta = horizontalAngle * m_calRA / 2;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_FocusB2[faceIndex] * cos(theta);
      Ny = m_skewing_cos_FocusB2[faceIndex] * sin(theta);
      Nz = m_skewing_sin_FocusB2[faceIndex];

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      int apd_temp = (udpData[23] & 0x7F);
      if (udpData[23] & 0x80)
        apd_temp = -apd_temp;

      // 计算笛卡尔坐标X,Y,Z
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        basic_point.confidence = confidence1;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        basic_point.confidence = confidence2;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

void LidarDevice::UseDecodeFocusB2Calib(const char *udpData,
                                        TWPointCloud::Points &points,
                                        unsigned int *sec, unsigned int *usec,
                                        float *maxAngle) {
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;
  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 196;

    unsigned int frameSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
    double frameMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    int blockFlag = (udpData[35 + offset] & 0xF0) >> 4;

    unsigned char hexMirror = udpData[35 + offset];
    hexMirror = hexMirror << 5;
    mirror = hexMirror >> 6;
    unsigned short faceIndex = mirror;

    // horizontalAngle表示点云水平角度(φ)
    int HextoAngle = TwoHextoInt(udpData[36 + offset], udpData[37 + offset]);
    horizontalAngle = HextoAngle * 0.01;

    PRE_LOAD_PCAP_FILE_CALCULATE

    for (int seq = 0; seq < 16; seq++) {
      // 重新解析每个点的水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * 12],
                                   udpData[37 + offset + seq * 12]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * 12],
                                     udpData[39 + offset + seq * 12]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * 12];
      double intensity_1 = ((double)hexChar1);

      double pulse_1 = OneHexHalfHextoInt(udpData[41 + offset + seq * 12],
                                          udpData[42 + offset + seq * 12])
                       * 0.032;

      double confidence1 = udpData[42 + offset + seq * 12] & 0x01;

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[43 + offset + seq * 12],
                                     udpData[44 + offset + seq * 12]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[45 + offset + seq * 12];
      double intensity_2 = ((double)hexChar2);

      double pulse_2 = OneHexHalfHextoInt(udpData[46 + offset + seq * 12],
                                          udpData[47 + offset + seq * 12])
                       * 0.032;

      double confidence2 = udpData[47 + offset + seq * 12] & 0x01;

      int channel = 16 * blockFlag + seq + 1;

      TWPoint basic_point;
      basic_point.angle = horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_FocusB2_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_FocusB2_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 转镜法线转过的角度 θ = φ / 2
      double theta = horizontalAngle * m_calRA / 2;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_FocusB2[faceIndex] * cos(theta);
      Ny = m_skewing_cos_FocusB2[faceIndex] * sin(theta);
      Nz = m_skewing_sin_FocusB2[faceIndex];

      // 计算笛卡尔坐标X,Y,Z
      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      int apd_temp = (udpData[23] & 0x7F);
      if (udpData[23] & 0x80)
        apd_temp = -apd_temp;

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = intensity_1;
        basic_point.confidence = confidence1;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = intensity_2;
        basic_point.confidence = confidence2;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
}

bool LidarDevice::UseDecodeFocusT(const char *udpData,
                                  TWPointCloud::Points &points,
                                  unsigned int *sec, unsigned int *usec,
                                  float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;

  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);
  int data_block = 10; // 每个data block 10字节
  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 164;

    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    // ptp
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    mirror = (udpData[35 + offset] & 0x06) >> 1;
    // unsigned short faceIndex = mirror;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                   udpData[37 + offset + seq * data_block]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * data_block],
                                     udpData[39 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * data_block];
      double intensity_1 = ((double)hexChar1);

      // double confidence1 = udpData[41 + offset + seq * 10];  //预留

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[42 + offset + seq * data_block],
                                     udpData[43 + offset + seq * data_block]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[44 + offset + seq * data_block];
      double intensity_2 = ((double)hexChar2);

      // double confidence2 = udpData[45 + offset + seq * 10];

      int channel = 16 * blocks_num + seq + 1;
      int laser_column = 0;
      if ((26 <= channel && channel <= 40 && channel % 2 == 0) || (57 <= channel && channel <= 64))
        laser_column = 1;
      else if ((9 <= channel && channel <= 23 && channel % 2 == 1) || (41 <= channel && channel <= 55 && channel % 2 == 1) || (65 <= channel && channel <= 72) || (81 <= channel && channel <= 88))
        laser_column = 2;
      else if ((1 <= channel && channel <= 8) || (25 <= channel && channel <= 39 && channel % 2 == 1) || (73 <= channel && channel <= 80) || (89 <= channel && channel <= 96))
        laser_column = 3;
      else if ((10 <= channel && channel <= 24 && channel % 2 == 0) || (42 <= channel && channel <= 56 && channel % 2 == 0))
        laser_column = 4;
      double theta = 0;                                                                      // 转镜法线转过的角度
      double alpha = m_alphaMap_FocusT.count(channel) ? m_alphaMap_FocusT.at(channel) : 0.0; // 修正角度

      double horizontalAngle_modify = 0;
      switch (laser_column) {
      case 1:
        theta = (horizontalAngle - 1.63 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 1.63;
        break;
      case 2:
        theta = (horizontalAngle - 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 0.82;
        break;
      case 3:
        theta = (horizontalAngle + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle;
        break;
      case 4:
        theta = (horizontalAngle + 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle + 0.82;
        break;
      default:
        break;
      }

      TWPoint basic_point;
      basic_point.angle = horizontalAngle_modify; // 需要修正
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_FocusT_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_FocusT_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // 转镜法线转过的角度 θ = φ / 2
      // double theta = horizontalAngle * m_calRA / 2;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_FocusT[mirror] * cos(theta);
      Ny = m_skewing_cos_FocusT[mirror] * sin(theta);
      Nz = m_skewing_sin_FocusT[mirror];

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      // APD温度，背面点标定使用
      int apd_temp = (udpData[23] & 0x7F);
      if (udpData[23] & 0x80)
        apd_temp = -apd_temp;

      // 计算笛卡尔坐标X,Y,Z
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        // basic_point.confidence = confidence1;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        // basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.intensity = intensity_2;
        // basic_point.confidence = confidence2;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        // basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeFocusT_2(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;

  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);

  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);
  int data_block = 6; // 每个data block 6字节
  for (int blocks_num = 0; blocks_num < 12; blocks_num++) {
    int offset = blocks_num * 100;

    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    // ptp
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    mirror = (udpData[35 + offset] & 0x06) >> 1;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                   udpData[37 + offset + seq * data_block]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * data_block],
                                     udpData[39 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * data_block];
      double intensity_1 = ((double)hexChar1);

      int channel =
        16 * (blocks_num < 6 ? blocks_num : blocks_num - 6) + seq + 1;
      int laser_column = 0;
      if ((26 <= channel && channel <= 40 && channel % 2 == 0) || (57 <= channel && channel <= 64))
        laser_column = 1;
      else if ((9 <= channel && channel <= 23 && channel % 2 == 1) || (41 <= channel && channel <= 55 && channel % 2 == 1) || (65 <= channel && channel <= 72) || (81 <= channel && channel <= 88))
        laser_column = 2;
      else if ((1 <= channel && channel <= 8) || (25 <= channel && channel <= 39 && channel % 2 == 1) || (73 <= channel && channel <= 80) || (89 <= channel && channel <= 96))
        laser_column = 3;
      else if ((10 <= channel && channel <= 24 && channel % 2 == 0) || (42 <= channel && channel <= 56 && channel % 2 == 0))
        laser_column = 4;
      double theta = 0;                                                                      // 转镜法线转过的角度
      double alpha = m_alphaMap_FocusT.count(channel) ? m_alphaMap_FocusT.at(channel) : 0.0; // 修正角度

      double horizontalAngle_modify = 0;
      // 转镜法线转过的角度 θ
      switch (laser_column) {
      case 1:
        theta = (horizontalAngle - 1.63 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 1.63;
        break;
      case 2:
        theta = (horizontalAngle - 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 0.82;
        break;
      case 3:
        theta = (horizontalAngle + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle;
        break;
      case 4:
        theta = (horizontalAngle + 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle + 0.82;
        break;
      default:
        break;
      }

      TWPoint basic_point;
      basic_point.angle = horizontalAngle_modify;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_FocusT_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_FocusT_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_FocusT[mirror] * cos(theta);
      Ny = m_skewing_cos_FocusT[mirror] * sin(theta);
      Nz = m_skewing_sin_FocusT[mirror];

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      int apd_temp = (udpData[23] & 0x7F);
      if (udpData[23] & 0x80)
        apd_temp = -apd_temp;

      // 计算笛卡尔坐标X,Y,Z
      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.intensity = intensity_1;
        // basic_point.confidence = confidence1;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        // basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeFocusTCalib(const char *udpData,
                                       TWPointCloud::Points &points,
                                       unsigned int *sec, unsigned int *usec,
                                       float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  double Nx = 0.0, Ny = 0.0, Nz = 0.0;
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  int data_block = 12;
  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // int blockFlag = (udpData[35 + offset] & 0xF0) >> 4;

    mirror = (udpData[35 + offset] & 0x06) >> 1;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                   udpData[37 + offset + seq * data_block]);
      horizontalAngle = HextoAngle * 0.01;
      horizontalAngle += m_MirrorHorAngleOffset[mirror];

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * data_block],
                                     udpData[39 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA;

      unsigned char hexChar1 = udpData[40 + offset + seq * data_block];
      double intensity_1 = ((double)hexChar1);

      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset + seq * data_block],
                           udpData[42 + offset + seq * data_block])
        * 0.032;

      // double confidence1 = udpData[42 + offset + seq * 12] & 0x01;

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[43 + offset + seq * data_block],
                                     udpData[44 + offset + seq * data_block]);
      double L_2 = hexToInt2 * m_calSimpleFPGA;

      unsigned char hexChar2 = udpData[45 + offset + seq * data_block];
      double intensity_2 = ((double)hexChar2);

      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset + seq * data_block],
                           udpData[47 + offset + seq * data_block])
        * 0.032;

      // double confidence2 = udpData[47 + offset + seq * 12] & 0x01;

      int channel = 16 * blocks_num + seq + 1;
      int laser_column = 0;
      if ((26 <= channel && channel <= 40 && channel % 2 == 0) || (57 <= channel && channel <= 64))
        laser_column = 1;
      else if ((9 <= channel && channel <= 23 && channel % 2 == 1) || (41 <= channel && channel <= 55 && channel % 2 == 1) || (65 <= channel && channel <= 72) || (81 <= channel && channel <= 88))
        laser_column = 2;
      else if ((1 <= channel && channel <= 8) || (25 <= channel && channel <= 39 && channel % 2 == 1) || (73 <= channel && channel <= 80) || (89 <= channel && channel <= 96))
        laser_column = 3;
      else if ((10 <= channel && channel <= 24 && channel % 2 == 0) || (42 <= channel && channel <= 56 && channel % 2 == 0))
        laser_column = 4;
      double theta = 0;                                                                      // 转镜法线转过的角度
      double alpha = m_alphaMap_FocusT.count(channel) ? m_alphaMap_FocusT.at(channel) : 0.0; // 修正角度
      double horizontalAngle_modify = 0;
      switch (laser_column) {
      case 1:
        theta = (horizontalAngle - 1.63 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 1.63;
        break;
      case 2:
        theta = (horizontalAngle - 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle - 0.82;
        break;
      case 3:
        theta = (horizontalAngle + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle;
        break;
      case 4:
        theta = (horizontalAngle + 0.82 + alpha) * m_calRA / 2;
        horizontalAngle_modify = horizontalAngle + 0.82;
        break;
      default:
        break;
      }

      TWPoint basic_point;
      basic_point.angle = horizontalAngle_modify;
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      // 计算各通道竖直角度（β）的正弦和余弦
      double cos_beta = m_verticalChannelAngle_FocusT_cos_vA_RA[channel - 1];
      double sin_beta = m_verticalChannelAngle_FocusT_sin_vA_RA[channel - 1];

      // 机芯发射光线单位向量 li = (-cosβ,0,sinβ)
      double Lx = -cos_beta;
      double Ly = 0;
      double Lz = sin_beta;

      // Nx = cosδcosθ
      // Ny = cosδsinθ
      // Nz = sinδ
      Nx = m_skewing_cos_FocusT[mirror] * cos(theta);
      Ny = m_skewing_cos_FocusT[mirror] * sin(theta);
      Nz = m_skewing_sin_FocusT[mirror];

      // 计算笛卡尔坐标X,Y,Z
      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      int apd_temp = (udpData[23] & 0x7F);
      if (udpData[23] & 0x80)
        apd_temp = -apd_temp;

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.intensity = intensity_1;
        // basic_point.confidence = confidence1;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        // basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.echo = 2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.intensity = intensity_2;
        // basic_point.confidence = confidence2;
        basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.apd_temp = apd_temp;
        // basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 10],
                                 udpData[39 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 10];
      double intensity_1 = hexIntensity1;

      int confidence1 = udpData[41 + offset_block + seq * 10] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[42 + offset_block + seq * 10],
                                 udpData[43 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[44 + offset_block + seq * 10];
      double intensity_2 = hexIntensity2;

      int confidence2 = udpData[45 + offset_block + seq * 10] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (channel >= 1 && channel <= 16) {
          theta += (-1.25) + m_Scope128PosLaserOffset[0];
          horAngle += 1.5;
        } else if (channel >= 17 && channel <= 32) {
          theta += (-1.25) + m_Scope128PosLaserOffset[1];
          horAngle += 1.5;
        } else if (channel >= 33 && channel <= 48) {
          theta += (-2.75) + m_Scope128PosLaserOffset[2];
          horAngle -= 1.5;
        } else if (channel >= 49 && channel <= 64) {
          theta += (-2.75) + m_Scope128PosLaserOffset[3];
          horAngle -= 1.5;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (channel >= 65 && channel <= 80) {
          theta += (2.75) + m_Scope128NegLaserOffset[3];
          horAngle += 1.5;
        } else if (channel >= 81 && channel <= 96) {
          theta += (2.75) + m_Scope128NegLaserOffset[2];
          horAngle += 1.5;
        } else if (channel >= 97 && channel <= 112) {
          theta += (1.25) + m_Scope128NegLaserOffset[1];
          horAngle -= 1.5;
        } else if (channel >= 113 && channel <= 128) {
          theta += (1.25) + m_Scope128NegLaserOffset[0];
          horAngle -= 1.5;
        }
      }

      // 极目客户需求：剔除通道数为50的，水平角度为[30, 40]度的点
      if (channel == 50 && horAngle >= 30 && horAngle <= 40) {
        continue;
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128P_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128P_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128P_sin;
        double cos_gamma = m_rotate_scp128P_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128N_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128N_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128N_sin;
        double cos_gamma = m_rotate_scp128N_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = intensity_1 * 0.128;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = intensity_2 * 0.128;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128_2(const char *udpData,
                                      TWPointCloud::Points &points,
                                      unsigned int *sec, unsigned int *usec,
                                      float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 12; blocks_num++) {
    int offset_block = blocks_num * 100;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 6],
                                       udpData[37 + offset_block + seq * 6]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 6],
                                 udpData[39 + offset_block + seq * 6]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 6];
      double intensity_1 = hexIntensity1;

      int confidence1 = udpData[41 + offset_block + seq * 6] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (channel >= 1 && channel <= 16) {
          theta += (-1.25) + m_Scope128PosLaserOffset[0];
          horAngle += 1.5;
        } else if (channel >= 17 && channel <= 32) {
          theta += (-1.25) + m_Scope128PosLaserOffset[1];
          horAngle += 1.5;
        } else if (channel >= 33 && channel <= 48) {
          theta += (-2.75) + m_Scope128PosLaserOffset[2];
          horAngle -= 1.5;
        } else if (channel >= 49 && channel <= 64) {
          theta += (-2.75) + m_Scope128PosLaserOffset[3];
          horAngle -= 1.5;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (channel >= 65 && channel <= 80) {
          theta += (2.75) + m_Scope128NegLaserOffset[3];
          horAngle += 1.5;
        } else if (channel >= 81 && channel <= 96) {
          theta += (2.75) + m_Scope128NegLaserOffset[2];
          horAngle += 1.5;
        } else if (channel >= 97 && channel <= 112) {
          theta += (1.25) + m_Scope128NegLaserOffset[1];
          horAngle -= 1.5;
        } else if (channel >= 113 && channel <= 128) {
          theta += (1.25) + m_Scope128NegLaserOffset[0];
          horAngle -= 1.5;
        }
      }

      // 极目客户需求：剔除通道数为50的，水平角度为[30, 40]度的点
      if (channel == 50 && horAngle >= 30 && horAngle <= 40) {
        continue;
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128P_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128P_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128P_sin;
        double cos_gamma = m_rotate_scp128P_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128N_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128N_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128N_sin;
        double cos_gamma = m_rotate_scp128N_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope_G_Calib(const char *udpData,
                                         TWPointCloud::Points &points,
                                         unsigned int *sec, unsigned int *usec,
                                         float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  std::set<std::pair<int, int>> observed_combinations;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset_block = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    observed_combinations.insert(
      {static_cast<int>(posOrNeg), static_cast<int>(mirror)});

    //    if (blockID != 0 && blockID != 1)
    //      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 12],
                                       udpData[37 + offset_block + seq * 12]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 12],
                                 udpData[39 + offset_block + seq * 12]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 12];
      double intensity_1 = hexIntensity1;

      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset_block + seq * 12],
                           udpData[42 + offset_block + seq * 12])
        * 0.032;

      int confidence1 = udpData[42 + offset_block + seq * 12] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 12],
                                 udpData[44 + offset_block + seq * 12]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 12];
      double intensity_2 = hexIntensity2;

      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset_block + seq * 12],
                           udpData[47 + offset_block + seq * 12])
        * 0.032;

      int confidence2 = udpData[47 + offset_block + seq * 12] & 0x01;

      int signal_mirror_seq = blockID * 16 + seq + 1;

      // 按 A/B/C 循环交错分布（1/2/3  mirror 0/1/2）
      int k = signal_mirror_seq - 1;          // 0 ~ 31
      int index_in_half = k * 3 + mirror;     // 0 ~ 95
      int base = posOrNeg ? 0 : 96;           // 正机芯开始于0，负机芯开始于96
      int channel = base + index_in_half + 1; // 最终通道号 1 - 192

      // 转镜角度 三角函数计算
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (channel >= 1 && channel <= 24) {
          theta += (-1.25) + m_ScopeGPosLaserOffset[0];
          horAngle += 1.5;
        } else if (channel >= 25 && channel <= 48) {
          theta += (-1.25) + m_ScopeGPosLaserOffset[1];
          horAngle += 1.5;
        } else if (channel >= 49 && channel <= 72) {
          theta += (-2.75) + m_ScopeGPosLaserOffset[2];
          horAngle -= 1.5;
        } else if (channel >= 73 && channel <= 96) {
          theta += (-2.75) + m_ScopeGPosLaserOffset[3];
          horAngle -= 1.5;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (channel >= 97 && channel <= 120) {
          theta += (2.75) + m_ScopeGNegLaserOffset[3];
          horAngle += 1.5;
        } else if (channel >= 121 && channel <= 144) {
          theta += (2.75) + m_ScopeGNegLaserOffset[2];
          horAngle += 1.5;
        } else if (channel >= 145 && channel <= 168) {
          theta += (1.25) + m_ScopeGNegLaserOffset[1];
          horAngle -= 1.5;
        } else if (channel >= 169 && channel <= 192) {
          theta += (1.25) + m_ScopeGNegLaserOffset[0];
          horAngle -= 1.5;
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scpGP_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scpGP_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scpGP_sin;
        double cos_gamma = m_rotate_scpGP_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scopeG[mirror] * cos_theta;
        Ny = m_skewing_cos_scopeG[mirror] * sin_theta;
        Nz = m_skewing_sin_scopeG[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scpGN_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scpGN_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scpGN_sin;
        double cos_gamma = m_rotate_scpGN_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scopeG[mirror] * cos_theta;
        Ny = m_skewing_cos_scopeG[mirror] * sin_theta;
        Nz = m_skewing_sin_scopeG[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128Calib(const char *udpData,
                                         TWPointCloud::Points &points,
                                         unsigned int *sec, unsigned int *usec,
                                         float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset_block = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 12],
                                       udpData[37 + offset_block + seq * 12]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 12],
                                 udpData[39 + offset_block + seq * 12]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 12];
      double intensity_1 = hexIntensity1;

      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset_block + seq * 12],
                           udpData[42 + offset_block + seq * 12])
        * 0.032;

      int confidence1 = udpData[42 + offset_block + seq * 12] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 12],
                                 udpData[44 + offset_block + seq * 12]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 12];
      double intensity_2 = hexIntensity2;

      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset_block + seq * 12],
                           udpData[47 + offset_block + seq * 12])
        * 0.032;

      int confidence2 = udpData[47 + offset_block + seq * 12] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (channel >= 1 && channel <= 16) {
          theta += (-1.25) + m_Scope128PosLaserOffset[0];
          horAngle += 1.5;
        } else if (channel >= 17 && channel <= 32) {
          theta += (-1.25) + m_Scope128PosLaserOffset[1];
          horAngle += 1.5;
        } else if (channel >= 33 && channel <= 48) {
          theta += (-2.75) + m_Scope128PosLaserOffset[2];
          horAngle -= 1.5;
        } else if (channel >= 49 && channel <= 64) {
          theta += (-2.75) + m_Scope128PosLaserOffset[3];
          horAngle -= 1.5;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (channel >= 65 && channel <= 80) {
          theta += (2.75) + m_Scope128NegLaserOffset[3];
          horAngle += 1.5;
        } else if (channel >= 81 && channel <= 96) {
          theta += (2.75) + m_Scope128NegLaserOffset[2];
          horAngle += 1.5;
        } else if (channel >= 97 && channel <= 112) {
          theta += (1.25) + m_Scope128NegLaserOffset[1];
          horAngle -= 1.5;
        } else if (channel >= 113 && channel <= 128) {
          theta += (1.25) + m_Scope128NegLaserOffset[0];
          horAngle -= 1.5;
        }
      }

      // 极目客户需求：剔除通道数为50的，水平角度为[30, 40]度的点
      if (channel == 50 && horAngle >= 30 && horAngle <= 40) {
        continue;
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128P_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128P_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128P_sin;
        double cos_gamma = m_rotate_scp128P_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128N_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128N_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128N_sin;
        double cos_gamma = m_rotate_scp128N_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128F(const char *udpData,
                                     TWPointCloud::Points &points,
                                     unsigned int *sec, unsigned int *usec,
                                     float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // L/R
    unsigned char hexLOrR = udpData[35 + offset_block];
    hexLOrR = hexLOrR << 7;
    unsigned short leftOrRight = hexLOrR >> 7;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    //
    double cos_delta = m_skewing_cos_scp256[mirror];
    double sin_delta = m_skewing_sin_scp256[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 10],
                                 udpData[39 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 10];
      double intensity_1 = hexIntensity1;

      int confidence1 = udpData[41 + offset_block + seq * 10];

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[42 + offset_block + seq * 10],
                                 udpData[43 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[44 + offset_block + seq * 10];
      double intensity_2 = hexIntensity2;

      int confidence2 = udpData[45 + offset_block + seq * 10];

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (leftOrRight) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // laser1/laser2
      int laser = (channel > 64) ? (((channel - 64) >= 1 && (channel - 64) <= 32) ? 1 : 2) : ((channel >= 1 && channel <= 32) ? 1 : 2);

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;
      if (1 == leftOrRight) // 左机芯
      {
        theta = (1 == laser) ? ((720.0 - horAngle) * 0.5 - 3.0) : ((720.0 - horAngle) * 0.5 - 1.0);
      } else // 右机芯
      {
        theta = (1 == laser) ? ((540.0 - horAngle) * 0.5 + 1.0) : ((540.0 - horAngle) * 0.5 + 3.0);
      }

      // v3
      if (m_scope256LaserVersion == 1 && m_scope256PLAngleCorrectFlag == 0) {
        if (1 == leftOrRight) // 左机芯 正机芯
        {
          theta = (720.0 - horAngle) * 0.5;
          if (channel >= 1 && channel <= 16)
            theta += m_Scope256LeftLaserOffset[0];
          else if (channel >= 17 && channel <= 32)
            theta += m_Scope256LeftLaserOffset[1];
          else if (channel >= 33 && channel <= 48)
            theta += m_Scope256LeftLaserOffset[2];
          else if (channel >= 49 && channel <= 64)
            theta += m_Scope256LeftLaserOffset[3];
        } else // 右机芯 负机芯
        {
          theta = (540.0 - horAngle) * 0.5;
          if (channel >= 65 && channel <= 80)
            theta += m_Scope256RightLaserOffset[3];
          else if (channel >= 81 && channel <= 96)
            theta += m_Scope256RightLaserOffset[2];
          else if (channel >= 97 && channel <= 112)
            theta += m_Scope256RightLaserOffset[1];
          else if (channel >= 113 && channel <= 128)
            theta += m_Scope256RightLaserOffset[0];
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;
      // 转镜法线转过的角度（θ）的正弦和余弦
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      if (1 == leftOrRight) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256L_sin_vA_RA[signal_mirror_seq * 2 - 1];
        double cos_beta =
          m_verticalChannelAngle_scp256L_cos_vA_RA[signal_mirror_seq * 2 - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256L_sin;
        double cos_gamma = m_rotate_scp256L_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256R_sin_vA_RA[signal_mirror_seq * 2 - 1];
        double cos_beta =
          m_verticalChannelAngle_scp256R_cos_vA_RA[signal_mirror_seq * 2 - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256R_sin;
        double cos_gamma = m_rotate_scp256R_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = leftOrRight;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = intensity_1 * 0.128;
        basic_point.confidence = confidence1;
        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = intensity_2 * 0.128;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128FCalib(const char *udpData,
                                          TWPointCloud::Points &points,
                                          unsigned int *sec, unsigned int *usec,
                                          float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset_block = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // L/R
    unsigned char hexLOrR = udpData[35 + offset_block];
    hexLOrR = hexLOrR << 7;
    unsigned short leftOrRight = hexLOrR >> 7;

    // mirror
    unsigned char hexMirror = udpData[35 + offset_block];
    hexMirror = hexMirror << 5;
    unsigned short mirror = hexMirror >> 6;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    //
    double cos_delta = m_skewing_cos_scp256[mirror];
    double sin_delta = m_skewing_sin_scp256[mirror];

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 12],
                                       udpData[37 + offset_block + seq * 12]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 12],
                                 udpData[39 + offset_block + seq * 12]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 12];
      double intensity_1 = hexIntensity1;

      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset_block + seq * 12],
                           udpData[42 + offset_block + seq * 12])
        * 0.032;

      int confidence1 = udpData[42 + offset_block + seq * 12] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 12],
                                 udpData[44 + offset_block + seq * 12]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 12];
      double intensity_2 = hexIntensity2;

      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset_block + seq * 12],
                           udpData[47 + offset_block + seq * 12])
        * 0.032;

      int confidence2 = udpData[47 + offset_block + seq * 12];

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (leftOrRight) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // laser1/laser2
      int laser = (channel > 64) ? (((channel - 64) >= 1 && (channel - 64) <= 32) ? 1 : 2) : ((channel >= 1 && channel <= 32) ? 1 : 2);

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;
      if (1 == leftOrRight) // 左机芯
      {
        theta = (1 == laser) ? ((720.0 - horAngle) * 0.5 - 3.0) : ((720.0 - horAngle) * 0.5 - 1.0);
      } else // 右机芯
      {
        theta = (1 == laser) ? ((540.0 - horAngle) * 0.5 + 1.0) : ((540.0 - horAngle) * 0.5 + 3.0);
      }

      // v3
      if (m_scope256LaserVersion == 1 && m_scope256PLAngleCorrectFlag == 0) {
        if (1 == leftOrRight) // 左机芯 正机芯
        {
          theta = (720.0 - horAngle) * 0.5;
          if (channel >= 1 && channel <= 16)
            theta += m_Scope256LeftLaserOffset[0];
          else if (channel >= 17 && channel <= 32)
            theta += m_Scope256LeftLaserOffset[1];
          else if (channel >= 33 && channel <= 48)
            theta += m_Scope256LeftLaserOffset[2];
          else if (channel >= 49 && channel <= 64)
            theta += m_Scope256LeftLaserOffset[3];
        } else // 右机芯 负机芯
        {
          theta = (540.0 - horAngle) * 0.5;
          if (channel >= 65 && channel <= 80)
            theta += m_Scope256RightLaserOffset[3];
          else if (channel >= 81 && channel <= 96)
            theta += m_Scope256RightLaserOffset[2];
          else if (channel >= 97 && channel <= 112)
            theta += m_Scope256RightLaserOffset[1];
          else if (channel >= 113 && channel <= 128)
            theta += m_Scope256RightLaserOffset[0];
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;
      // 转镜法线转过的角度（θ）的正弦和余弦
      double sin_theta = sin(theta * m_calRA);
      double cos_theta = cos(theta * m_calRA);

      double Nx = cos_delta * cos_theta;
      double Ny = -cos_delta * sin_theta;
      double Nz = sin_delta;

      if (1 == leftOrRight) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256L_sin_vA_RA[signal_mirror_seq * 2 - 1];
        double cos_beta =
          m_verticalChannelAngle_scp256L_cos_vA_RA[signal_mirror_seq * 2 - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256L_sin;
        double cos_gamma = m_rotate_scp256L_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp256R_sin_vA_RA[signal_mirror_seq * 2 - 1];
        double cos_beta =
          m_verticalChannelAngle_scp256R_cos_vA_RA[signal_mirror_seq * 2 - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp256R_sin;
        double cos_gamma = m_rotate_scp256R_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = leftOrRight;
      basic_point.channel = channel;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.confidence = confidence1;
        basic_point.echo = 1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.confidence = confidence2;
        basic_point.echo = 2;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

// 用户协议双回波
bool LidarDevice::UseDecodeTW360(const char *udpData,
                                 TWPointCloud::Points &points,
                                 unsigned int *sec, unsigned int *usec,
                                 float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  int data_block = 10;
  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    mirror = (udpData[35 + offset] & 0x06) >> 1;

    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                   udpData[37 + offset + seq * data_block]);
      horizontalAngle = HextoAngle * 0.01;

      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[38 + offset + seq * data_block],
                                     udpData[39 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA_TW360;

      unsigned char hexChar1 = udpData[40 + offset + seq * data_block];
      double intensity_1 = ((double)hexChar1);

      double confidence1 = udpData[41 + offset + seq * data_block] & 0x01;

      // 点云径向距离L_2
      double hexToInt2 = TwoHextoInt(udpData[42 + offset + seq * data_block],
                                     udpData[43 + offset + seq * data_block]);
      double L_2 = hexToInt2 * m_calSimpleFPGA_TW360;

      unsigned char hexChar2 = udpData[44 + offset + seq * data_block];
      double intensity_2 = ((double)hexChar2);

      double confidence2 = udpData[45 + offset + seq * data_block] & 0x01;

      int channel =
        16 * (blocks_num < 3 ? blocks_num : blocks_num - 3) + seq + 1;

      double horizontalAngle_modify = 0;
      // todo
      int laser_blockSize = m_channelNumber / m_laserBlock; // 每块的大小,12
      int laser_blockNum =
        (channel - 1) / laser_blockSize; // 计算当前channel所在的块号(0-based)

      // 判断块号是奇数还是偶数
      if (laser_blockNum % 2 == 0) {
        // 偶数块(0,2,4,6)使用偏移量1
        horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
      } else {
        // 奇数块(1,3,5,7)使用偏移量2
        horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_2;
      }

      TWPoint basic_point;
      basic_point.angle = 360 - horizontalAngle; // 显示时，逆时针为正
      basic_point.mirror = mirror;
      basic_point.channel = channel;

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      double alpha = horizontalAngle_modify * m_calRA; // 水平角度转换为弧度
      if (_echoNum & Echo1) {
        basic_point.x =
          L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos(alpha) + m_R_TW360 * cos(alpha);
        basic_point.y =
          L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin(-alpha) + m_R_TW360 * sin(-alpha);
        basic_point.z =
          L_1 * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 1;
        basic_point.distance = distanceReal;
        basic_point.intensity = intensity_1;
        basic_point.confidence = confidence1;
        // basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.distance_raw = L_1;
        // basic_point.apd_temp = apd_temp;
        //  basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x =
          L_2 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos(alpha) + m_R_TW360 * cos(alpha);
        basic_point.y =
          L_2 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin(-alpha) + m_R_TW360 * sin(-alpha);
        basic_point.z =
          L_2 * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 2;
        basic_point.distance = distanceReal;
        basic_point.intensity = intensity_2;
        basic_point.confidence = confidence2;
        // basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.distance_raw = L_2;
        // basic_point.apd_temp = apd_temp;
        //  basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

// 用户协议单回波
bool LidarDevice::UseDecodeTW360_2(const char *udpData,
                                   TWPointCloud::Points &points,
                                   unsigned int *sec, unsigned int *usec,
                                   float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
    blockMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;
  // 判断包计数是否连续
  int now_udp_count = TwoHextoInt(udpData[6], udpData[7]);
  int now_frame_count = TwoHextoInt(udpData[4], udpData[5]);
  if (_cur_udp_count != -1 && now_udp_count != 1 && now_udp_count != _cur_udp_count + 1) {
    std::ostringstream oss;
    oss << "Detected UDP discontinuous, Current frame:" << now_frame_count
        << ", Current udp:" << now_udp_count << ", Last udp:" << _cur_udp_count
        << ", UDP Packet Time:" << blockSecond << "." << std::setw(6)
        << std::setfill('0') << blockMicrosecond << " s";
    std::string exceptionMsg = oss.str();
    _udpDiscontinuousExceptions.push_back(exceptionMsg);
  }
  int data_block = 4;
  int laser_blockNum = 0;
  int last_laser_blockNum = -1;
  // horizontalAngle表示点云水平角度(φ)
  int HextoAngle = TwoHextoInt(udpData[34], udpData[35]);
  double horizontalAngle = HextoAngle * 0.01;
  double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
  // 使用查找表优化三角函数计算，提高性能
  double cos_alpha = getTW360Cos(horizontalAngle_modify);
  double sin_alpha = getTW360Sin(horizontalAngle_modify);
  double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
  double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);
  for (int blocks_num = 0; blocks_num < 5; blocks_num++) {
    int offset = blocks_num * 196;
    int HextoAngle = TwoHextoInt(udpData[34 + offset], udpData[35 + offset]);
    horizontalAngle = HextoAngle * 0.01;
    // ptp  因为上传的均为0，所以不进行解析
    // int offsetMicrosecond =
    //     TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    // double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    // unsigned int blockSecond =
    //     (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    // unsigned int blockMicrosecond =
    //     (totalMicrosecond >= 1000000)
    //         ? (unsigned int)(totalMicrosecond - 1000000)
    //         : (unsigned int)totalMicrosecond;

    // mirror = (udpData[35 + offset] & 0x06) >> 1;

    for (int seq = 0; seq < 48; seq++) {
      int channel = seq + 1;
      if ((channel - 1) % _is_verticalSampleInterval != 0) {
        continue;
      }
      int laser_blockNum =
        (channel - 1) / m_laser_blockSize; // 计算当前channel所在的块号(0-based)
      if (laser_blockNum != last_laser_blockNum) {
        last_laser_blockNum = laser_blockNum;

        // 判断块号是奇数还是偶数
        if (laser_blockNum % 2 == 0) {
          // 偶数块(0,2,4,6)使用偏移量1
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
        } else {
          // 奇数块(1,3,5,7)使用偏移量2
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_2;
        }
        // 使用查找表优化三角函数计算，提高性能
        cos_alpha = getTW360Cos(horizontalAngle_modify);
        sin_alpha = getTW360Sin(horizontalAngle_modify);
        cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
        sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);

        int blockMicrosecond_corrected =
          blockMicrosecond - 20.0 * laser_blockNum;
        blockMicrosecond_corrected =
          blockMicrosecond_corrected + 100 * blocks_num;
        if (blockMicrosecond_corrected < 0) {
          blockSecond_out = blockSecond - 1;
          blockMicrosecond_out = 1000000 + blockMicrosecond_corrected;
        } else {
          blockSecond_out = blockSecond;
          blockMicrosecond_out = blockMicrosecond_corrected;
        }
      }
      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                     udpData[37 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA_TW360;

      double intensity =
        OneHexHalfHextoInt(udpData[38 + offset + seq * data_block],
                           udpData[39 + offset + seq * data_block])
        * 0.0625;

      double confidence = udpData[39 + offset + seq * data_block] & 0x01;

      TWPoint basic_point;
      basic_point.angle = 360 - horizontalAngle;
      basic_point.mirror = 1;
      basic_point.channel = channel;

      basic_point.t_sec = blockSecond_out;
      basic_point.t_usec = blockMicrosecond_out;

      double alpha = horizontalAngle_modify * m_calRA; // 水平角度转换为弧度
      if (_echoNum & Echo1) {
        basic_point.x =
          L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos_alpha + m_R_TW360 * cos_horialpha0;
        basic_point.y =
          -L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin_alpha + m_R_TW360 * sin_horialpha0;
        basic_point.z =
          L_1 * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 1;
        basic_point.distance = distanceReal;
        basic_point.distance_raw = L_1;
        basic_point.intensity = intensity;
        basic_point.confidence = confidence;
        // basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        // basic_point.apd_temp = apd_temp;
        //  basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeTW360_96(const char *udpData,
                                    TWPointCloud::Points &points,
                                    unsigned int *sec, unsigned int *usec,
                                    float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
    blockMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;

  int data_block = 4;
  int last_laser_blockNum = -1;
  // horizontalAngle表示点云水平角度(φ)
  int HextoAngle = TwoHextoInt(udpData[34], udpData[35]);
  double horizontalAngle = HextoAngle * 0.01;
  double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;

  // 使用查找表优化三角函数计算，提高性能
  double cos_alpha = getTW360Cos(horizontalAngle_modify);
  double sin_alpha = getTW360Sin(horizontalAngle_modify);
  double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
  double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);

  for (int blocks_num = 0; blocks_num < 2; blocks_num++) {
    int offset = blocks_num * 388;
    int HextoAngle = TwoHextoInt(udpData[34 + offset], udpData[35 + offset]);
    horizontalAngle = HextoAngle * 0.01;

    for (int seq = 0; seq < 96; seq++) {
      int channel = seq + 1;
      if ((channel - 1) % _is_verticalSampleInterval != 0) {
        continue;
      }
      int laser_blockNum =
        (channel - 1) / m_laser_blockSize; // 计算当前channel所在的块号(0-based)
      if (laser_blockNum != last_laser_blockNum) {
        last_laser_blockNum = laser_blockNum;

        // 判断块号是奇数还是偶数
        if (laser_blockNum % 2 == 0) {
          // 偶数块(0,2,4,6)使用偏移量1
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
        } else {
          // 奇数块(1,3,5,7)使用偏移量2
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_2;
        }
        // 使用查找表优化三角函数计算，提高性能
        cos_alpha = getTW360Cos(horizontalAngle_modify);
        sin_alpha = getTW360Sin(horizontalAngle_modify);
        cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
        sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);

        int blockMicrosecond_corrected =
          blockMicrosecond - 20.0 * laser_blockNum;
        blockMicrosecond_corrected =
          blockMicrosecond_corrected + 100 * blocks_num;
        if (blockMicrosecond_corrected < 0) {
          blockSecond_out = blockSecond - 1;
          blockMicrosecond_out = 1000000 + blockMicrosecond_corrected;
        } else {
          blockSecond_out = blockSecond;
          blockMicrosecond_out = blockMicrosecond_corrected;
        }
      }
      // 点云径向距离L_1
      double hexToInt1 = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                     udpData[37 + offset + seq * data_block]);
      double L_1 = hexToInt1 * m_calSimpleFPGA_TW360;

      double intensity =
        OneHexHalfHextoInt(udpData[38 + offset + seq * data_block],
                           udpData[39 + offset + seq * data_block])
        * 0.0625;

      double confidence = udpData[39 + offset + seq * data_block] & 0x01;

      TWPoint basic_point;
      basic_point.angle = 360 - horizontalAngle;
      basic_point.mirror = 1;
      basic_point.channel = channel;
      basic_point.t_sec = blockSecond_out;
      basic_point.t_usec = blockMicrosecond_out;

      if (_echoNum & Echo1) {
        basic_point.x =
          L_1 * m_verticalChannelAngle_TW360_96_cos_vA_RA[channel - 1] *
            cos_alpha +
          m_R_TW360 * cos_horialpha0;
        basic_point.y =
          -L_1 * m_verticalChannelAngle_TW360_96_cos_vA_RA[channel - 1] *
            sin_alpha +
          m_R_TW360 * sin_horialpha0;
        basic_point.z =
          L_1 * m_verticalChannelAngle_TW360_96_sin_vA_RA[channel - 1] +
          m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y +
               basic_point.z * basic_point.z);
        basic_point.echo = 1;
        basic_point.distance = distanceReal;
        basic_point.distance_raw = L_1;
        basic_point.intensity = intensity;
        basic_point.confidence = confidence;
        basic_point.state = 0;
        basic_point.label = 0;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeTW360Calib(const char *udpData,
                                      TWPointCloud::Points &points,
                                      unsigned int *sec, unsigned int *usec,
                                      float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  unsigned int blockSecond = *sec;
  unsigned int blockMicrosecond = *usec;
  if (_is_lidar_time) {
    blockSecond =
      FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
    blockMicrosecond =
      FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  }
  unsigned int blockSecond_out = blockSecond;
  unsigned int blockMicrosecond_out = blockMicrosecond;
  // 判断包计数是否连续
  int now_udp_count = TwoHextoInt(udpData[6], udpData[7]);
  int now_frame_count = TwoHextoInt(udpData[4], udpData[5]);
  if (_cur_udp_count != -1 && now_udp_count != 1 && now_udp_count != _cur_udp_count + 1) {
    std::ostringstream oss;
    oss << "Detected UDP discontinuous, Current frame:" << now_frame_count
        << ", Current udp:" << now_udp_count << ", Last udp:" << _cur_udp_count
        << ", UDP Packet Time:" << blockSecond << "." << std::setw(6)
        << std::setfill('0') << blockMicrosecond << " s";
    std::string exceptionMsg = oss.str();
    _udpDiscontinuousExceptions.push_back(exceptionMsg);
  }

  int data_block = 12;
  int laser_blockNum = 0;
  int last_laser_blockNum = -1;
  // horizontalAngle表示点云水平角度(φ)
  int HextoAngle = TwoHextoInt(udpData[36], udpData[37]);
  double horizontalAngle = HextoAngle * 0.01;
  double horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
  // 使用查找表优化三角函数计算，提高性能
  double cos_alpha = getTW360Cos(horizontalAngle_modify);
  double sin_alpha = getTW360Sin(horizontalAngle_modify);
  double cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
  double sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset = blocks_num * 196;
    // mirror = (udpData[35 + offset] & 0x06) >> 1;
    for (int seq = 0; seq < 16; seq++) {
      int channel =
        16 * (blocks_num < 3 ? blocks_num : blocks_num - 3) + seq + 1;
      if ((channel - 1) % _is_verticalSampleInterval != 0) {
        continue;
      }
      // std::cout <<channel<<std::endl;
      int laser_blockNum =
        (channel - 1) / m_laser_blockSize; // 计算当前channel所在的块号(0-based)

      if (laser_blockNum != last_laser_blockNum) {
        last_laser_blockNum = laser_blockNum;
        HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                 udpData[37 + offset + seq * data_block]);
        horizontalAngle = HextoAngle * 0.01;
        // 判断块号是奇数还是偶数
        if (laser_blockNum % 2 == 0) {
          // 偶数块(0,2,4,6)使用偏移量1
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
        } else {
          // 奇数块(1,3,5,7)使用偏移量2
          horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_2;
        }
        // 使用查找表优化三角函数计算，提高性能
        cos_alpha = getTW360Cos(horizontalAngle_modify);
        sin_alpha = getTW360Sin(horizontalAngle_modify);
        cos_horialpha0 = getTW360Cos(horizontalAngle + m_alpha0);
        sin_horialpha0 = getTW360Sin(horizontalAngle + m_alpha0);

        int blockMicrosecond_corrected =
          blockMicrosecond - 20.0 * laser_blockNum;
        blockMicrosecond_corrected = (blocks_num < 3) ? (blockMicrosecond_corrected - 100) : blockMicrosecond_corrected;
        if (blockMicrosecond_corrected < 0) {
          blockSecond_out = blockSecond - 1;
          blockMicrosecond_out = 1000000 + blockMicrosecond_corrected;
        } else {
          blockSecond_out = blockSecond;
          blockMicrosecond_out = blockMicrosecond_corrected;
        }
      }
      TWPoint basic_point;
      basic_point.angle = 360 - horizontalAngle;
      basic_point.mirror = 1;
      basic_point.channel = channel;

      basic_point.t_sec = blockSecond_out;
      basic_point.t_usec = blockMicrosecond_out;

      if (_echoNum & Echo1) {
        // 点云径向距离L_1
        double L_1 = TwoHextoInt(udpData[38 + offset + seq * data_block],
                                 udpData[39 + offset + seq * data_block])
                     * m_calSimpleFPGA_TW360;

        //        std::cout << "999999+++L_1 " << L_1 << " seq: " << seq
        //                  << " offset: " << offset << std::endl;

        // [TODO]: No valid information has been uploaded for the intensity_1
        // field yet unsigned char hexChar1 = udpData[40 + offset + seq *
        // data_block]; double intensity_1 = ((double)hexChar1);

        double pulse_1 =
          OneHexHalfHextoInt(udpData[41 + offset + seq * data_block],
                             udpData[42 + offset + seq * data_block])
          * 0.0625;

        basic_point.x =
          L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos_alpha + m_R_TW360 * cos_horialpha0;
        basic_point.y =
          -L_1 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin_alpha + m_R_TW360 * sin_horialpha0;
        basic_point.z =
          L_1 * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;

        basic_point.intensity = std::min<double>(255.0, pulse_1);
        basic_point.confidence = udpData[42 + offset + seq * data_block] & 0x01;

        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 1;
        basic_point.distance = distanceReal;
        basic_point.pulse = pulse_1;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.distance_raw = L_1;
        // basic_point.encoding_interval = _encoding_interval;
        // basic_point.apd_temp = apd_temp;
        //  basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        // 点云径向距离L_2
        double hexToInt2 = TwoHextoInt(udpData[43 + offset + seq * data_block],
                                       udpData[44 + offset + seq * data_block]);
        double L_2 = hexToInt2 * m_calSimpleFPGA_TW360;

        // unsigned char hexChar2 = udpData[45 + offset + seq * data_block];
        // double intensity_2 = ((double)hexChar2);

        double pulse_2 =
          OneHexHalfHextoInt(udpData[46 + offset + seq * data_block],
                             udpData[47 + offset + seq * data_block])
          * 0.0625;

        double confidence2 = udpData[47 + offset + seq * data_block] & 0x01;

        basic_point.x =
          L_2 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos_alpha + m_R_TW360 * cos_horialpha0;
        basic_point.y =
          -L_2 * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin_alpha + m_R_TW360 * sin_horialpha0;
        basic_point.z =
          L_2 * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;

        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 2;
        basic_point.distance = distanceReal;
        basic_point.pulse = pulse_2;
        basic_point.intensity = std::min<double>(255.0, pulse_2);
        basic_point.confidence = confidence2;
        // basic_point.encoding_interval = _encoding_interval;
        basic_point.state = 0;
        basic_point.label = 0;
        basic_point.distance_raw = L_2;
        // basic_point.apd_temp = apd_temp;
        //  basic_point.pulseCodeInterval = udpData[24] * 10;
        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeTW360Debug(const char *udpData,
                                      TWPointCloud::Points &points,
                                      unsigned int *sec, unsigned int *usec,
                                      float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX
  double horizontalAngle = 0;
  unsigned short mirror = 0;
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  int data_block = 20;

  for (int blocks_num = 0; blocks_num < 3; blocks_num++) {
    int offset = blocks_num * 324;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset], udpData[33 + offset]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;
    mirror = (udpData[35 + offset] & 0x06) >> 1;
    unsigned int blockSecond_tmp = _is_lidar_time ? blockSecond : *sec;
    unsigned int blockMicrosecond_tmp =
      _is_lidar_time ? blockMicrosecond : *usec;
    for (int seq = 0; seq < 16; seq++) {
      // horizontalAngle表示点云水平角度(φ)
      int HextoAngle = TwoHextoInt(udpData[36 + offset + seq * data_block],
                                   udpData[37 + offset + seq * data_block]);
      horizontalAngle = HextoAngle * 0.01;

      // 点云径向距离：回波1上升沿距离L_1_up_edge
      double hexToInt1_up_edge =
        TwoHextoInt(udpData[38 + offset + seq * data_block],
                    udpData[39 + offset + seq * data_block]);
      double L_1_up_edge = hexToInt1_up_edge * m_calSimpleFPGA_TW360;
      // 点云径向距离：回波1下降沿距离L_1_down_edge
      double hexToInt1_down_edge =
        TwoHextoInt(udpData[40 + offset + seq * data_block],
                    udpData[41 + offset + seq * data_block]);
      double L_1_down_edge = hexToInt1_down_edge * m_calSimpleFPGA_TW360;

      double peak_1 = TwoHextoInt(udpData[42 + offset + seq * data_block],
                                  udpData[43 + offset + seq * data_block]);
      double pulse_1 = (L_1_down_edge - L_1_up_edge) / 0.15;

      //  点云径向距离：回波2上升沿距离L_2_up_edge
      double hexToInt2_up_edge =
        TwoHextoInt(udpData[44 + offset + seq * data_block],
                    udpData[45 + offset + seq * data_block]);
      double L_2_up_edge = hexToInt2_up_edge * m_calSimpleFPGA_TW360;
      //  点云径向距离：回波2下降沿距离L_2_down_edge
      double hexToInt2_down_edge =
        TwoHextoInt(udpData[46 + offset + seq * data_block],
                    udpData[47 + offset + seq * data_block]);
      double L_2_down_edge = hexToInt2_down_edge * m_calSimpleFPGA_TW360;

      double peak_2 = TwoHextoInt(udpData[48 + offset + seq * data_block],
                                  udpData[49 + offset + seq * data_block]);
      double pulse_2 = (L_2_down_edge - L_2_up_edge) / 0.15;
      //  点云径向距离：回波3上升沿距离L_3_up_edge
      double hexToInt3_up_edge =
        TwoHextoInt(udpData[50 + offset + seq * data_block],
                    udpData[51 + offset + seq * data_block]);
      double L_3_up_edge = hexToInt3_up_edge * m_calSimpleFPGA_TW360;
      //  点云径向距离：回波3下降沿距离L_3_down_edge
      double hexToInt3_down_edge =
        TwoHextoInt(udpData[52 + offset + seq * data_block],
                    udpData[53 + offset + seq * data_block]);
      double L_3_down_edge = hexToInt3_down_edge * m_calSimpleFPGA_TW360;

      double peak_3 = TwoHextoInt(udpData[54 + offset + seq * data_block],
                                  udpData[55 + offset + seq * data_block]);
      double pulse_3 = (L_3_down_edge - L_3_up_edge) / 0.15;

      int channel = 16 * blocks_num + seq + 1;

      double horizontalAngle_modify = 0;
      int laser_blockSize = m_channelNumber / m_laserBlock; // 每块的大小,12
      int laser_blockNum =
        (channel - 1) / laser_blockSize; // 计算当前channel所在的块号(0-based)
      // 判断块号是奇数还是偶数
      if (laser_blockNum % 2 == 0) {
        // 偶数块(0,2,4,6)使用偏移量1
        horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_1;
      } else {
        // 奇数块(1,3,5,7)使用偏移量2
        horizontalAngle_modify = horizontalAngle + m_laserBlockOffset_2;
      }

      TWPoint basic_point;
      basic_point.angle = 360 - horizontalAngle;
      basic_point.mirror = mirror;
      basic_point.channel = channel;

      basic_point.t_sec = blockSecond_tmp;
      basic_point.t_usec = blockMicrosecond_tmp;

      double alpha = horizontalAngle_modify * m_calRA; // 水平角度转换为弧度
      if (_echoNum & Echo1) {
        basic_point.x =
          L_1_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos(alpha) + m_R_TW360 * cos(alpha);
        basic_point.y =
          L_1_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin(-alpha) + m_R_TW360 * sin(-alpha);
        basic_point.z =
          L_1_up_edge * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 1;
        basic_point.distance = distanceReal;
        basic_point.pulse = pulse_1;
        basic_point.state = 0;
        basic_point.label = 0;

        basic_point.distance_up_edge = L_1_up_edge;
        basic_point.distance_down_edge = L_1_down_edge;
        basic_point.peak = peak_1;

        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x =
          L_2_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos(alpha) + m_R_TW360 * cos(alpha);
        basic_point.y =
          L_2_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin(-alpha) + m_R_TW360 * sin(-alpha);
        basic_point.z =
          L_2_up_edge * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 2;
        basic_point.distance = distanceReal;
        basic_point.pulse = pulse_2;

        basic_point.state = 0;
        basic_point.label = 0;

        basic_point.distance_up_edge = L_2_up_edge;
        basic_point.distance_down_edge = L_2_down_edge;
        basic_point.peak = peak_2;

        points.push_back(std::move(basic_point));
      }
      if (_echoNum & Echo3) {
        basic_point.x =
          L_3_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * cos(alpha) + m_R_TW360 * cos(alpha);
        basic_point.y =
          L_3_up_edge * m_verticalChannelAngle_TW360_cos_vA_RA[channel - 1] * sin(-alpha) + m_R_TW360 * sin(-alpha);
        basic_point.z =
          L_3_up_edge * m_verticalChannelAngle_TW360_sin_vA_RA[channel - 1] + m_Z_TW360;
        double distanceReal =
          sqrt(basic_point.x * basic_point.x + basic_point.y * basic_point.y + basic_point.z * basic_point.z);
        basic_point.echo = 3;
        basic_point.distance = distanceReal;
        basic_point.pulse = pulse_3;

        basic_point.state = 0;
        basic_point.label = 0;

        basic_point.distance_up_edge = L_3_up_edge;
        basic_point.distance_down_edge = L_3_down_edge;
        basic_point.peak = peak_3;

        points.push_back(std::move(basic_point));
      }
    }
  }
  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128S(const char *udpData,
                                     TWPointCloud::Points &points,
                                     unsigned int *sec, unsigned int *usec,
                                     float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 8; blocks_num++) {
    int offset_block = blocks_num * 164;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 10],
                                       udpData[37 + offset_block + seq * 10]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 10],
                                 udpData[39 + offset_block + seq * 10]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 10];
      double intensity_1 = hexIntensity1;

      int confidence1 = udpData[41 + offset_block + seq * 10] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[42 + offset_block + seq * 10],
                                 udpData[43 + offset_block + seq * 10]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[44 + offset_block + seq * 10];
      double intensity_2 = hexIntensity2;

      int confidence2 = udpData[45 + offset_block + seq * 10] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (signal_mirror_seq % 8 == 1) {
          theta += (-3.32) + m_Scope128SPosLaserOffset[0];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (-2.94) + m_Scope128SPosLaserOffset[1];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (-2.57) + m_Scope128SPosLaserOffset[2];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (-2.19) + m_Scope128SPosLaserOffset[3];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (-1.81) + m_Scope128SPosLaserOffset[4];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (-1.43) + m_Scope128SPosLaserOffset[5];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (-1.06) + m_Scope128SPosLaserOffset[6];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (-0.68) + m_Scope128SPosLaserOffset[7];
          horAngle += 2.63;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (signal_mirror_seq % 8 == 1) {
          theta += (0.68) + m_Scope128SNegLaserOffset[7];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (1.06) + m_Scope128SNegLaserOffset[6];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (1.43) + m_Scope128SNegLaserOffset[5];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (1.81) + m_Scope128SNegLaserOffset[4];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (2.19) + m_Scope128SNegLaserOffset[3];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (2.57) + m_Scope128SNegLaserOffset[2];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (2.94) + m_Scope128SNegLaserOffset[1];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (3.32) + m_Scope128SNegLaserOffset[0];
          horAngle += 2.63;
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SP_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SP_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SP_sin;
        double cos_gamma = m_rotate_scp128SP_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SN_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SN_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SN_sin;
        double cos_gamma = m_rotate_scp128SN_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = intensity_1 * 0.128;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = intensity_2 * 0.128;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128S_2(const char *udpData,
                                       TWPointCloud::Points &points,
                                       unsigned int *sec, unsigned int *usec,
                                       float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 12; blocks_num++) {
    int offset_block = blocks_num * 100;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 6],
                                       udpData[37 + offset_block + seq * 6]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 6],
                                 udpData[39 + offset_block + seq * 6]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 6];
      double intensity_1 = hexIntensity1;

      int confidence1 = udpData[41 + offset_block + seq * 6] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;
        if (signal_mirror_seq % 8 == 1) {
          theta += (-3.32) + m_Scope128SPosLaserOffset[0];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (-2.94) + m_Scope128SPosLaserOffset[1];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (-2.57) + m_Scope128SPosLaserOffset[2];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (-2.19) + m_Scope128SPosLaserOffset[3];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (-1.81) + m_Scope128SPosLaserOffset[4];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (-1.43) + m_Scope128SPosLaserOffset[5];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (-1.06) + m_Scope128SPosLaserOffset[6];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (-0.68) + m_Scope128SPosLaserOffset[7];
          horAngle += 2.63;
        }
      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;
        if (signal_mirror_seq % 8 == 1) {
          theta += (0.68) + m_Scope128SNegLaserOffset[7];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (1.06) + m_Scope128SNegLaserOffset[6];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (1.43) + m_Scope128SNegLaserOffset[5];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (1.81) + m_Scope128SNegLaserOffset[4];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (2.19) + m_Scope128SNegLaserOffset[3];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (2.57) + m_Scope128SNegLaserOffset[2];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (2.94) + m_Scope128SNegLaserOffset[1];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (3.32) + m_Scope128SNegLaserOffset[0];
          horAngle += 2.63;
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SP_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SP_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SP_sin;
        double cos_gamma = m_rotate_scp128SP_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SN_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SN_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SN_sin;
        double cos_gamma = m_rotate_scp128SN_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScope128SCalib(const char *udpData,
                                          TWPointCloud::Points &points,
                                          unsigned int *sec, unsigned int *usec,
                                          float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  for (int blocks_num = 0; blocks_num < 6; blocks_num++) {
    int offset_block = blocks_num * 196;

    // ptp
    int offsetMicrosecond =
      TwoHextoInt(udpData[32 + offset_block], udpData[33 + offset_block]);
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1;
    unsigned int blockSecond =
      (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond =
      (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    // Positive or Negative 0:Neg 1:Pos
    unsigned short posOrNeg = udpData[35 + offset_block] & 0x01;

    // mirror
    unsigned short mirror = (udpData[35 + offset_block] >> 1) & 0x03;
    int blockID = (udpData[35 + offset_block] & 0xF0) >> 4;

    if (blockID != 0 && blockID != 1)
      continue;

    if (mirror != 0 && mirror != 1 && mirror != 2)
      continue;

    for (int seq = 0; seq < 16; seq++) {
      // 2Byte 36-37 解析点云水平角度φ
      double hexHorAngle = TwoHextoInt(udpData[36 + offset_block + seq * 12],
                                       udpData[37 + offset_block + seq * 12]);
      double horAngle = hexHorAngle * 0.01;
      horAngle += m_MirrorHorAngleOffset[mirror];

      // L1 2Byte 40-41
      double hexL1 = TwoHextoInt(udpData[38 + offset_block + seq * 12],
                                 udpData[39 + offset_block + seq * 12]);
      double L_1 = hexL1 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity1 = udpData[40 + offset_block + seq * 12];
      double intensity_1 = hexIntensity1;

      double pulse_1 =
        OneHexHalfHextoInt(udpData[41 + offset_block + seq * 12],
                           udpData[42 + offset_block + seq * 12])
        * 0.032;

      int confidence1 = udpData[42 + offset_block + seq * 12] & 0x01;

      // L2 2Byte
      double hexL2 = TwoHextoInt(udpData[43 + offset_block + seq * 12],
                                 udpData[44 + offset_block + seq * 12]);
      double L_2 = hexL2 * m_calSimpleFPGA;

      // intensity 0-255
      unsigned char hexIntensity2 = udpData[45 + offset_block + seq * 12];
      double intensity_2 = hexIntensity2;

      double pulse_2 =
        OneHexHalfHextoInt(udpData[46 + offset_block + seq * 12],
                           udpData[47 + offset_block + seq * 12])
        * 0.032;

      int confidence2 = udpData[47 + offset_block + seq * 12] & 0x01;

      // 通道计算
      int channel = -1;
      int signal_mirror_seq = blockID * 16 + seq + 1;

      if (posOrNeg) {
        if (0 == mirror) {
          channel = signal_mirror_seq * 2 - 1;
        } else if (1 == mirror || 2 == mirror) {
          channel = signal_mirror_seq * 2;
        }
      } else {
        if (0 == mirror) {
          channel = 64 + signal_mirror_seq * 2 - 1;
        } else if (2 == mirror || 1 == mirror) {
          channel = 64 + signal_mirror_seq * 2;
        }
      }

      // 转镜角度 三角函数计算 （θ：参照PDF定义）
      double theta = 0;

      if (1 == posOrNeg) // 左机芯 正机芯
      {
        theta = horAngle / 2; // + 30;

        if (signal_mirror_seq % 8 == 1) {
          theta += (-3.32) + m_Scope128SPosLaserOffset[0];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (-2.94) + m_Scope128SPosLaserOffset[1];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (-2.57) + m_Scope128SPosLaserOffset[2];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (-2.19) + m_Scope128SPosLaserOffset[3];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (-1.81) + m_Scope128SPosLaserOffset[4];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (-1.43) + m_Scope128SPosLaserOffset[5];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (-1.06) + m_Scope128SPosLaserOffset[6];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (-0.68) + m_Scope128SPosLaserOffset[7];
          horAngle += 2.63;
        }

      } else // 右机芯 负机芯
      {
        theta = horAngle / 2 + 90; //+ 120;

        if (signal_mirror_seq % 8 == 1) {
          theta += (0.68) + m_Scope128SNegLaserOffset[7];
          horAngle -= 2.63;
        } else if (signal_mirror_seq % 8 == 2) {
          theta += (1.06) + m_Scope128SNegLaserOffset[6];
          horAngle -= 1.88;
        } else if (signal_mirror_seq % 8 == 3) {
          theta += (1.43) + m_Scope128SNegLaserOffset[5];
          horAngle -= 1.13;
        } else if (signal_mirror_seq % 8 == 4) {
          theta += (1.81) + m_Scope128SNegLaserOffset[4];
          horAngle -= 0.38;
        } else if (signal_mirror_seq % 8 == 5) {
          theta += (2.19) + m_Scope128SNegLaserOffset[3];
          horAngle += 0.38;
        } else if (signal_mirror_seq % 8 == 6) {
          theta += (2.57) + m_Scope128SNegLaserOffset[2];
          horAngle += 1.13;
        } else if (signal_mirror_seq % 8 == 7) {
          theta += (2.94) + m_Scope128SNegLaserOffset[1];
          horAngle += 1.88;
        } else if (signal_mirror_seq % 8 == 0) {
          theta += (3.32) + m_Scope128SNegLaserOffset[0];
          horAngle += 2.63;
        }
      }

      double Lx = 0.0;
      double Ly = 0.0;
      double Lz = 0.0;

      double Nx = 0.0;
      double Ny = 0.0;
      double Nz = 0.0;

      // Positive
      if (1 == posOrNeg) {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SP_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SP_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SP_sin;
        double cos_gamma = m_rotate_scp128SP_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        // 转镜法线转过的角度（θ）的正弦和余弦
        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];

      } else {
        // 计算各通道竖直角度（β）的正弦和余弦
        double sin_beta =
          m_verticalChannelAngle_scp128SN_sin_vA_RA[signal_mirror_seq - 1];
        double cos_beta =
          m_verticalChannelAngle_scp128SN_cos_vA_RA[signal_mirror_seq - 1];

        // 计算出射光线与X轴夹角（γ）的正弦和余弦
        double sin_gamma = m_rotate_scp128SN_sin;
        double cos_gamma = m_rotate_scp128SN_cos;

        // 机芯发射光线单位向量li = (cosβcosγ,-cosβsinγ,sinβ)
        Lx = cos_beta * cos_gamma;
        Ly = -cos_beta * sin_gamma;
        Lz = sin_beta;

        double sin_theta = sin(theta * m_calRA);
        double cos_theta = cos(theta * m_calRA);

        Nx = m_skewing_cos_scope128S[mirror] * cos_theta;
        Ny = m_skewing_cos_scope128S[mirror] * sin_theta;
        Nz = m_skewing_sin_scope128S[mirror];
      }

      double dot_product = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horAngle;
      basic_point.mirror = mirror;
      basic_point.left_right = posOrNeg;
      basic_point.channel = channel;

      basic_point.back_point = IsBackPoint(basic_point);

      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if (_echoNum & Echo1) {
        basic_point.x = L_1 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_1 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_1 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_1;
        basic_point.distance = L_1;
        basic_point.pulse = pulse_1;
        basic_point.echo = 1;
        basic_point.confidence = confidence1;
        points.push_back(std::move(basic_point));
      }

      if (_echoNum & Echo2) {
        basic_point.x = L_2 * (Lx - 2 * dot_product * Nx);
        basic_point.y = L_2 * (Ly - 2 * dot_product * Ny);
        basic_point.z = L_2 * (Lz - 2 * dot_product * Nz);

        basic_point.intensity = intensity_2;
        basic_point.distance = L_2;
        basic_point.pulse = pulse_2;
        basic_point.echo = 2;
        basic_point.confidence = confidence2;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScopeX(const char *udpData,
                                          TWPointCloud::Points &points,
                                          unsigned int *sec, unsigned int *usec,
                                          float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  unsigned int frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  int data_block = 2; // 数据块数

  for (int blocks_num = 0; blocks_num < data_block; blocks_num++) {
    int offset = blocks_num * 388; // 块偏移
    unsigned int offsetMicrosecond = TwoHextoInt(udpData[32 + offset], udpData[33 + offset]); // 相对帧时间戳的块微秒时间戳偏移
    double totalMicrosecond = frameMicrosecond + offsetMicrosecond * 0.1; // 总微秒时间，利用总微秒时间转换成秒和微秒时间
    unsigned int blockSecond = (totalMicrosecond >= 1000000) ? (frameSecond + 1) : frameSecond;
    unsigned int blockMicrosecond = (totalMicrosecond >= 1000000) ? (unsigned int)(totalMicrosecond - 1000000) : (unsigned int)totalMicrosecond;

    uint8_t mirror = (udpData[35 + offset] & 0x03); // 镜面标识 0:A 1:B 2:C
    
    // 水平夹角
    uint16_t rawHorAngle =(((static_cast<uint16_t>(static_cast<uint8_t>(udpData[34 + offset])) << 8) | static_cast<uint8_t>(udpData[35 + offset])) >> 2);
    double horizontalAngle = 0.04 * rawHorAngle; 

    for (int seq = 0; seq < 96; seq++) {

      int channel = seq + 1; // 通道号

      double horizontalAngleModify = horizontalAngle + m_horizontalChannelAngle_ScopeX[channel - 1];
      uint16_t rawDistance = TwoHextoInt(udpData[36 + offset + seq * 4], udpData[37 + offset + seq * 4]);

      double distance1 = rawDistance * m_calSimpleFPGA_TW360;
      uint16_t rawIntensity = OneHexHalfHextoInt(udpData[38 + offset + seq * 4], udpData[39 + offset + seq * 4]);

      double intensity1 = rawIntensity * 0.0625;
      uint8_t confidence1 = (udpData[39 + offset + seq * 4] & 0x0F);

      double Lx = -m_verticalChannelAngle_ScopeX_cos_vA_RA[channel - 1];
      double Ly = 0.0;
      double Lz = m_verticalChannelAngle_ScopeX_sin_vA_RA[channel - 1];

      double theta = horizontalAngleModify * m_calRA / 2; 

      double Nx = m_skewing_cos_scopex[mirror] * cos(theta);
      double Ny = m_skewing_cos_scopex[mirror] * sin(theta);
      double Nz = m_skewing_sin_scopex[mirror];

      double dotProduct = Lx * Nx + Ly * Ny + Lz * Nz;

      TWPoint basic_point;
      basic_point.angle = horizontalAngleModify; // 需要修正
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;
      if (_is_lidar_time) {
        basic_point.t_sec = blockSecond;
        basic_point.t_usec = blockMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if(_echoNum & Echo1) {
        basic_point.x = distance1 * (Lx - 2 * dotProduct * Nx);
        basic_point.y = distance1 * (Ly - 2 * dotProduct * Ny);
        basic_point.z = distance1 * (Lz - 2 * dotProduct * Nz);
        basic_point.echo = 1;
        basic_point.distance = distance1;
        basic_point.confidence = confidence1;
        basic_point.intensity = intensity1;
        basic_point.state = 0;
        basic_point.label = 0;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::UseDecodeScopeX_2(const char *udpData,
                                          TWPointCloud::Points &points,
                                          unsigned int *sec, unsigned int *usec,
                                          float *maxAngle) {
  PRE_LOAD_PCAP_FILE_CALCULATE_EX

  // ptp
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  unsigned int frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  int frame_cycle_cout = TwoHextoInt(udpData[4], udpData[5]);

  int data_block = 6; // 数据块数

  for (int blocks_num = 0; blocks_num < data_block; blocks_num++) {
    int offset = blocks_num * 196; // 块偏移

    // 水平夹角
    unsigned int rawHorAngle = TwoHextoInt(udpData[32 + offset], udpData[33 + offset]); // 相对帧时间戳的块微秒时间戳偏移
    double horizontalAngle = rawHorAngle * 0.01; // 总微秒时间，利用总微秒时间转换成秒和微秒时间

    unsigned int mirror = (udpData[35 + offset] & 0x06) >> 1; // 镜面标识 0:A 1:B 2:C
    
    for (int seq = 0; seq < 16; seq++) {
  
      int channel = 16 * blocks_num + seq + 1; // 通道号

      // 水平夹角（补偿后）
      double horizontalAngleModify = horizontalAngle + m_horizontalChannelAngle_ScopeX[channel - 1];

      // 回波1 径向距离
      unsigned int rawDistance1 = TwoHextoInt(udpData[36 + offset + seq * 12], udpData[37 + offset + seq * 12]);
      double distance1 = rawDistance1 * m_calSimpleFPGA_TW360;
      // 回波1 脉宽
      unsigned int rawPulse1 = OneHexHalfHextoInt(udpData[38 + offset + seq * 12], udpData[39 + offset + seq * 12]);
      double pulse1 = rawPulse1 * 0.009375;
      // 回波1 强度
      unsigned int rawIntensity1 =
          ((static_cast<unsigned char>(udpData[39 + offset + seq * 12]) & 0x0F) << 8) |
          static_cast<unsigned char>(udpData[40 + offset + seq * 12]);
      double intensity1 = rawIntensity1 * 0.0625;

      // 回波2 径向距离
      unsigned int rawDistance2 = TwoHextoInt(udpData[42 + offset + seq * 12], udpData[43 + offset + seq * 12]);
      double distance2 = rawDistance2 * m_calSimpleFPGA_TW360;
      // 回波2 脉宽
      unsigned int rawPulse2 = OneHexHalfHextoInt(udpData[44 + offset + seq * 12], udpData[45 + offset + seq * 12]);
      double pulse2 = rawPulse2 * 0.009375;
      // 回波2 强度
      unsigned int rawIntensity2 =
          ((static_cast<unsigned char>(udpData[45 + offset + seq * 12]) & 0x0F) << 8) |
          static_cast<unsigned char>(udpData[46 + offset + seq * 12]);
      double intensity2 = rawIntensity2 * 0.0625;

      double theta = horizontalAngleModify * m_calRA / 2; 

      double Lx = -m_verticalChannelAngle_ScopeX_cos_vA_RA[channel - 1];
      double Ly = 0.0;
      double Lz = m_verticalChannelAngle_ScopeX_sin_vA_RA[channel - 1];

      double Nx = m_skewing_cos_scopex[mirror] * cos(theta);
      double Ny = m_skewing_cos_scopex[mirror] * sin(theta);
      double Nz = m_skewing_sin_scopex[mirror];

      double dotProduct = Lx * Nx + Ly * Ny + Lz * Nz; // 过程计算点积

      TWPoint basic_point;
      basic_point.angle = horizontalAngleModify; // 需要修正
      basic_point.mirror = mirror;
      basic_point.channel = channel;
      basic_point.cycle_count = frame_cycle_cout;
      if (_is_lidar_time) {
        basic_point.t_sec = frameSecond;
        basic_point.t_usec = frameMicrosecond;
      } else {
        basic_point.t_sec = *sec;
        basic_point.t_usec = *usec;
      }

      if(_echoNum & Echo1) {
        basic_point.x = distance1 * (Lx - 2 * dotProduct * Nx);
        basic_point.y = distance1 * (Ly - 2 * dotProduct * Ny);
        basic_point.z = distance1 * (Lz - 2 * dotProduct * Nz);
        basic_point.echo = 1;
        basic_point.distance = distance1;
        basic_point.intensity = intensity1;
        basic_point.pulse = pulse1;
        basic_point.state = 0;
        basic_point.label = 0;
        points.push_back(std::move(basic_point));
      }
      if(_echoNum & Echo2) {
        basic_point.x = distance2 * (Lx - 2 * dotProduct * Nx);
        basic_point.y = distance2 * (Ly - 2 * dotProduct * Ny);
        basic_point.z = distance2 * (Lz - 2 * dotProduct * Nz);
        basic_point.echo = 2;
        basic_point.distance = distance2;
        basic_point.intensity = intensity2;
        basic_point.pulse = pulse2;
        basic_point.state = 0;
        basic_point.label = 0;
        points.push_back(std::move(basic_point));
      }
    }
  }

  USEDECODE_COMMON_RETURN
}

bool LidarDevice::DecodeTensor16(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTensor16(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTensor16(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle);
  }

  return framed;
}

bool LidarDevice::DecodeTensor32(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTensor32(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTensor32(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeScope192(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope192(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeScope192(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeDuetto(const char *udpData, unsigned int *sec,
                               unsigned int *usec, float *maxAngle,
                               uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeDuetto(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeDuetto(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 1);
  }

  return framed;
}

bool LidarDevice::DecodeTempoA1(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTempoA1(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTempoA1(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeTempoA2(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTempoA2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTempoA2(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeTempoA3(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTempoA3(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTempoA3(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeTempoA4(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTempoA4(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTempoA4(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeTempoA4Calib(const char *udpData, unsigned int *sec,
                                     unsigned int *usec, float *maxAngle,
                                     uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTempoA4Calib(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTempoA4Calib(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeTensor48(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    if (PCF_type == 0x00) {
      UseDecodeTensor48(udpData, points, sec, usec, maxAngle);
    } else if (PCF_type == 0x02) {
      UseDecodeTensor48_2(udpData, points, sec, usec, maxAngle);
    }

    PointCloudCallback(points, framed, frameIndex);
  } else {
    if (PCF_type == 0x00) {
      UseDecodeTensor48(udpData, points, sec, usec, maxAngle);
    } else if (PCF_type == 0x02) {
      UseDecodeTensor48_2(udpData, points, sec, usec, maxAngle);
    }

    return PointCloudCallback(points, maxAngle, 1);
  }

  return framed;
}

bool LidarDevice::DecodeTensor48Calib(const char *udpData, unsigned int *sec,
                                      unsigned int *usec, float *maxAngle,
                                      uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTensor48Calib(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTensor48Calib(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 1);
  }

  return framed;
}

bool LidarDevice::DecodeTensor48Depth(const char *udpData, unsigned int *sec,
                                      unsigned int *usec, float *maxAngle,
                                      uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeTensor48Depth(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeTensor48Depth(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 1, -1, 0);
  }

  return framed;
}

bool LidarDevice::DecodeScope256(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  // char udpDatas[1500] = {0};
  // memcpy(udpDatas, udpData, 1348);
  // WallThicknessScope256(udpDatas);

  if (_parsed) {
    UseDecodeScope256(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);

  } else if (!_cycle_count_frame_split) {
    UseDecodeScope256(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 1, 0);
  } else {
    bool frameSplit = UseDecodeScope256(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      // points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope256Depth(const char *udpData, unsigned int *sec,
                                      unsigned int *usec, float *maxAngle,
                                      uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope256Depth(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeScope256Depth(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 1, 0, 0);
  }

  return framed;
}

bool LidarDevice::DecodeFocusB1(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusB1(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeFocusB1(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeFocusB2(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  if (_parsed) {
    UseDecodeFocusB2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeFocusB2(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeFocusB2Calib(const char *udpData, unsigned int *sec,
                                     unsigned int *usec, float *maxAngle,
                                     uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusB2Calib(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeFocusB2Calib(udpData, points, sec, usec, maxAngle);
    return PointCloudCallback(points, maxAngle, 0);
  }

  return framed;
}

bool LidarDevice::DecodeFocusB2_64(const char *udpData, unsigned int *sec,
                                   unsigned int *usec, float *maxAngle,
                                   uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusB2Calib(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    UseDecodeFocusB2Calib(udpData, points, sec, usec, maxAngle);
    // return PointCloudCallback(points, maxAngle, 0);
    return PointCloudCallback(points, maxAngle);
  }

  return framed;
}

bool LidarDevice::DecodeFocusT(const char *udpData, unsigned int *sec,
                               unsigned int *usec, float *maxAngle,
                               uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusT(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeFocusT(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}
bool LidarDevice::DecodeFocusT_2(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusT_2(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeFocusT_2(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeFocusTCalib(const char *udpData, unsigned int *sec,
                                    unsigned int *usec, float *maxAngle,
                                    uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeFocusTCalib(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit =
      UseDecodeFocusTCalib(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScope128(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128_2(const char *udpData, unsigned int *sec,
                                   unsigned int *usec, float *maxAngle,
                                   uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128_2(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScope128_2(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope_G_Calib(const char *udpData, unsigned int *sec,
                                      unsigned int *usec, float *maxAngle,
                                      uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope_G_Calib(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit =
      UseDecodeScope_G_Calib(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128Calib(const char *udpData, unsigned int *sec,
                                      unsigned int *usec, float *maxAngle,
                                      uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128Calib(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit =
      UseDecodeScope128Calib(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128F(const char *udpData, unsigned int *sec,
                                  unsigned int *usec, float *maxAngle,
                                  uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128F(udpData, points, sec, usec, maxAngle);
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScope128F(udpData, points, sec, usec, maxAngle);
    if (!maxAngle)
      PointCloudCallback(points, frameSplit, frameIndex);

    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128FCalib(const char *udpData, unsigned int *sec,
                                       unsigned int *usec, float *maxAngle,
                                       uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  bool frameSplit =
    UseDecodeScope128FCalib(udpData, points, sec, usec, maxAngle);
  if (_parsed) {
    PointCloudCallback(points, framed, frameIndex);
  } else {
    if (!maxAngle)
      PointCloudCallback(points, frameSplit, frameIndex);

    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360(const char *udpData, unsigned int *sec,
                              unsigned int *usec, float *maxAngle,
                              uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  const int periodBefore = _period_count;

  if (_parsed) {
    UseDecodeTW360(udpData, points, sec, usec, maxAngle);
    FinishTW360Packet(points, framed, frameIndex, periodBefore);
  } else {
    bool frameSplit = UseDecodeTW360(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      FinishTW360Packet(points, frameSplit, frameIndex, periodBefore);
    }
    return frameSplit;
  }

  return framed;
}
bool LidarDevice::DecodeTW360_2(const char *udpData, unsigned int *sec,
                                unsigned int *usec, float *maxAngle,
                                uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  const int periodBefore = _period_count;

  if (_parsed) {
    UseDecodeTW360_2(udpData, points, sec, usec, maxAngle);
    FinishTW360Packet(points, framed, frameIndex, periodBefore);
  } else {
    bool frameSplit = UseDecodeTW360_2(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      FinishTW360Packet(points, frameSplit, frameIndex, periodBefore);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360_96(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  const int periodBefore = _period_count;

  if (_parsed) {
    UseDecodeTW360_96(udpData, points, sec, usec, maxAngle);
    FinishTW360Packet(points, framed, frameIndex, periodBefore);
  } else {
    bool frameSplit = UseDecodeTW360_96(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      FinishTW360Packet(points, frameSplit, frameIndex, periodBefore);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeTW360Calib(const char *udpData, unsigned int *sec,
                                   unsigned int *usec, float *maxAngle,
                                   uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  const int periodBefore = _period_count;

  if (_parsed) {
    UseDecodeTW360Calib(udpData, points, sec, usec, maxAngle);
    FinishTW360Packet(points, framed, frameIndex, periodBefore);
  } else {
    bool frameSplit = UseDecodeTW360Calib(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      FinishTW360Packet(points, frameSplit, frameIndex, periodBefore);
    }
    return frameSplit;
  }

  return framed;
}
bool LidarDevice::DecodeTW360Debug(const char *udpData, unsigned int *sec,
                                   unsigned int *usec, float *maxAngle,
                                   uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);
  const int periodBefore = _period_count;

  if (_parsed) {
    UseDecodeTW360Debug(udpData, points, sec, usec, maxAngle);
    FinishTW360Packet(points, framed, frameIndex, periodBefore);
  } else {
    bool frameSplit = UseDecodeTW360Debug(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      FinishTW360Packet(points, frameSplit, frameIndex, periodBefore);
    }
    return frameSplit;
  }

  return framed;
}
bool LidarDevice::DecodeScope128S(const char *udpData, unsigned int *sec,
                                  unsigned int *usec, float *maxAngle,
                                  uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128S(udpData, points, sec, usec, maxAngle);
    // points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScope128S(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      // points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128S_2(const char *udpData, unsigned int *sec,
                                    unsigned int *usec, float *maxAngle,
                                    uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128S_2(udpData, points, sec, usec, maxAngle);
    // points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit =
      UseDecodeScope128S_2(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      // points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScope128SCalib(const char *udpData, unsigned int *sec,
                                       unsigned int *usec, float *maxAngle,
                                       uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScope128SCalib(udpData, points, sec, usec, maxAngle);
    // points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit =
      UseDecodeScope128SCalib(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      // points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScopeX(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScopeX(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScopeX(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

bool LidarDevice::DecodeScopeX_2(const char *udpData, unsigned int *sec,
                                 unsigned int *usec, float *maxAngle,
                                 uint64_t frameIndex, bool framed) {
  TWPointCloud::Points points;
  points.reserve(300);

  if (_parsed) {
    UseDecodeScopeX_2(udpData, points, sec, usec, maxAngle);
    points[points.size() - 1].framesplit = framed;
    PointCloudCallback(points, framed, frameIndex);
  } else {
    bool frameSplit = UseDecodeScopeX_2(udpData, points, sec, usec, maxAngle);
    if (!maxAngle) {
      points[points.size() - 1].framesplit = frameSplit;
      PointCloudCallback(points, frameSplit, frameIndex);
    }
    return frameSplit;
  }

  return framed;
}

void LidarDevice::SetDuettoVerticalAngleType(int type, double offsetVerAngleL,
                                             double offsetVerAngleR) {
  // Duetto
  for (int i = 0; i < 16; i++) {
    double vA_L = m_verticalChannelsAngle_Duetto16L[i] + offsetVerAngleL;
    m_verticalChannelAngle_Duetto16L_cos_vA_RA[i] = cos(vA_L * m_calRA);
    m_verticalChannelAngle_Duetto16L_sin_vA_RA[i] = sin(vA_L * m_calRA);

    double vA_R = m_verticalChannelsAngle_Duetto16R[i] + offsetVerAngleR;
    m_verticalChannelAngle_Duetto16R_cos_vA_RA[i] = cos(vA_R * m_calRA);
    m_verticalChannelAngle_Duetto16R_sin_vA_RA[i] = sin(vA_R * m_calRA);
  }
}

void LidarDevice::DecodeDIFImp(const char *udpData,
                               DeviceInfoFrame &deviceInfoFrame,
                               unsigned int *t_sec, unsigned int *t_usec) {
  deviceInfoFrame.header =
    FourHexToInt(udpData[0], udpData[1], udpData[2], udpData[3]);
  _nowDIF_count = FourHexToInt(udpData[4], udpData[5], udpData[6], udpData[7]);
  // std::cout << "_nowDIF_count:" << _nowDIF_count << ", _lastDIF_count:" <<
  // _lastDIF_count << std::endl;
  deviceInfoFrame.deviceType =
    FourHexToInt(udpData[8], udpData[9], udpData[10], udpData[11]);
  deviceInfoFrame.deviceNumber =
    FourHexToInt(udpData[12], udpData[13], udpData[14], udpData[15]);

  char version[16] = {'\0'};

  // ps版本号
  snprintf(version, sizeof(version), "%d.%d.%d", udpData[17], udpData[18],
           udpData[19]);

  deviceInfoFrame.psVersion = version;
  // pl版本号
  snprintf(version, sizeof(version), "%d.%d.%d", udpData[21], udpData[22],
           udpData[23]);
  deviceInfoFrame.plVersion = version;

  deviceInfoFrame.protocalType = (udpData[31] & 0xF0) >> 4;
  deviceInfoFrame.workMode = udpData[32];
  deviceInfoFrame.workStatus = udpData[33];

  unsigned int frameSecond =
    FourHexToInt(udpData[40], udpData[41], udpData[42], udpData[43]);
  double frameMicrosecond =
    FourHexToInt(udpData[44], udpData[45], udpData[46], udpData[47]) * 0.1;
  _nowDIFstamp = frameSecond * 1000 + frameMicrosecond / 1000; // 单位ms
  if (!_isLidarReady)
    _DIFstamp_sec = frameSecond;

  // std::cout<<"Test:main_hardware_number:"<<std::hex<<deviceInfoFrame.main_hardware_number<<std::endl;

  // 拷贝原始dif数据
  memcpy(deviceInfoFrame.privateData, udpData, 1024);

#ifdef __linux__
  if (!_isLidarReady && (deviceInfoFrame.psVersion != "")) {
    SPDLOG_INFO("Device Type: {}", deviceInfoFrame.deviceType);
    SPDLOG_INFO("Device Number: {}", deviceInfoFrame.deviceNumber);
    SPDLOG_INFO("Ps Version: {}", deviceInfoFrame.psVersion);
    SPDLOG_INFO("Pl Version: {}", deviceInfoFrame.plVersion);
  }
#endif
  if (IsTw360LidarType(_lidarType)) { // TW360 / Halo96 型号解析DIF
    DecodeDIFImp_TW360(udpData, deviceInfoFrame, t_sec, t_usec);
  } else if (_lidarType == LT_ScopeX) {
    // SN 起始字节 244+24，长度 21。未用完的字节以 0 或空格填充，截断规则与 TW360 相同。
    constexpr int kScopeXSnOffset = 244 + 24;
    constexpr int kSnLen = 21;
    std::string sn(reinterpret_cast<const char *>(&udpData[kScopeXSnOffset]), kSnLen);
    const size_t nul_pos = sn.find('\0');
    if (nul_pos != std::string::npos) {
      sn.resize(nul_pos);
    }
    while (!sn.empty() && sn.back() == ' ') {
      sn.pop_back();
    }
    deviceInfoFrame.SNCode = sn;

    // 网络配置从 392+56 起，字段顺序与 TW360（98+196）相同。
    constexpr int kNet = 392 + 56;
    char addr[16] = {'\0'};
    snprintf(addr, sizeof(addr), "%d.%d.%d.%d",
             (unsigned char)udpData[kNet + 0], (unsigned char)udpData[kNet + 1],
             (unsigned char)udpData[kNet + 2], (unsigned char)udpData[kNet + 3]);
    deviceInfoFrame.local_addr = addr;
    snprintf(addr, sizeof(addr), "%d.%d.%d.%d",
             (unsigned char)udpData[kNet + 4], (unsigned char)udpData[kNet + 5],
             (unsigned char)udpData[kNet + 6], (unsigned char)udpData[kNet + 7]);
    deviceInfoFrame.local_gateway = addr;
    snprintf(addr, sizeof(addr), "%d.%d.%d.%d",
             (unsigned char)udpData[kNet + 8], (unsigned char)udpData[kNet + 9],
             (unsigned char)udpData[kNet + 10], (unsigned char)udpData[kNet + 11]);
    deviceInfoFrame.local_subnet_mask = addr;
    snprintf(addr, sizeof(addr), "%d.%d.%d.%d",
             (unsigned char)udpData[kNet + 12], (unsigned char)udpData[kNet + 13],
             (unsigned char)udpData[kNet + 14], (unsigned char)udpData[kNet + 15]);
    deviceInfoFrame.send_addr = addr;
    deviceInfoFrame.send_port_PCF = TwoHextoInt(udpData[kNet + 16], udpData[kNet + 17]);
    deviceInfoFrame.send_port_DIF = TwoHextoInt(udpData[kNet + 18], udpData[kNet + 19]);
    deviceInfoFrame.send_port_IMU = TwoHextoInt(udpData[kNet + 20], udpData[kNet + 21]);
  }

  {
    std::lock_guard<std::mutex> lock(_mutex);
    _diag_lastFrame = deviceInfoFrame;
  }

  // 计算收到dif时的时间戳
  _receivedDIFstamp = CalNowTime();

  if (!_is_lidar_time) // 如果使用系统时间，则用当前帧的dif时间戳与系统时间对比
  {
    _lastDIFstamp =
      static_cast<uint64_t>(*t_sec) * 1000 + *t_usec / 1000; // 单位ms
    _nowDIFstamp = _receivedDIFstamp;
  }

  // 不同型号雷达的处理逻辑
  ProcessLidarSpecificLogic(frameSecond);

  // ScopeX2 的雷达有单独就绪位
  if(_lidarType == LT_ScopeX) 
    _isLidarReady = ((udpData[30] & 0x01) == 0x01);
  else
    _isLidarReady = (deviceInfoFrame.psVersion != "");

  _lastDIF_count = _nowDIF_count;
  _lastDIFstamp = _nowDIFstamp; // 单位us
}

void LidarDevice::DecodeDIFImp_TW360(const char *udpData,
                                     DeviceInfoFrame &deviceInfoFrame,
                                     unsigned int *t_sec,
                                     unsigned int *t_usec) {
  // 1.解析SN码
  // SNCode 协议字段固定 21 字节，未用完部分以 0 填充，直接构造会把尾部'\0'存入
  // std::string 造成日志显示乱码
  std::string asciiStr(reinterpret_cast<const char *>(&udpData[98 + 24]), 21);
  // 截断到第一个 \0（如果存在）
  size_t nul_pos = asciiStr.find('\0');
  if (nul_pos != std::string::npos) {
    asciiStr.resize(nul_pos);
  }
  // 去掉尾部空格(有的设备可能以空格补齐)
  while (!asciiStr.empty() && (asciiStr.back() == ' ')) {
    asciiStr.pop_back();
  }
  deviceInfoFrame.SNCode = asciiStr;

  // 2.PS/PL版本号
  char version[16] = {'\0'};
  char _local_addr[16] = {'\0'};
  char _send_addr[16] = {'\0'};
  char _local_gateway[16] = {'\0'};
  char _local_subnet_mask[16] = {'\0'};
  snprintf(version, sizeof(version), "%02x.%02x.%02x.%02x",
           (unsigned char)udpData[16], (unsigned char)udpData[17],
           (unsigned char)udpData[18], (unsigned char)udpData[19]);

  deviceInfoFrame.psVersion = version;

  snprintf(version, sizeof(version), "%02x.%02x.%02x.%02x",
           (unsigned char)udpData[20], (unsigned char)udpData[21],
           (unsigned char)udpData[22], (unsigned char)udpData[23]);

  deviceInfoFrame.plVersion = version;

  // 3.从excel中解析设备信息
  snprintf(_local_addr, sizeof(_local_addr), "%d.%d.%d.%d",
           (unsigned char)udpData[98 + 196], (unsigned char)udpData[98 + 197],
           (unsigned char)udpData[98 + 198], (unsigned char)udpData[98 + 199]);
  deviceInfoFrame.local_addr = _local_addr;
  snprintf(_send_addr, sizeof(_send_addr), "%d.%d.%d.%d",
           (unsigned char)udpData[98 + 208], (unsigned char)udpData[98 + 209],
           (unsigned char)udpData[98 + 210], (unsigned char)udpData[98 + 211]);
  deviceInfoFrame.send_addr = _send_addr;
  snprintf(_local_gateway, sizeof(_local_gateway), "%d.%d.%d.%d",
           (unsigned char)udpData[98 + 200], (unsigned char)udpData[98 + 201],
           (unsigned char)udpData[98 + 202], (unsigned char)udpData[98 + 203]);
  deviceInfoFrame.local_gateway = _local_gateway;
  snprintf(_local_subnet_mask, sizeof(_local_subnet_mask), "%d.%d.%d.%d",
           (unsigned char)udpData[98 + 204], (unsigned char)udpData[98 + 205],
           (unsigned char)udpData[98 + 206], (unsigned char)udpData[98 + 207]);
  deviceInfoFrame.local_subnet_mask = _local_subnet_mask;
  deviceInfoFrame.send_port_PCF =
    TwoHextoInt(udpData[98 + 212], udpData[98 + 213]);
  deviceInfoFrame.send_port_DIF =
    TwoHextoInt(udpData[98 + 214], udpData[98 + 215]);
  deviceInfoFrame.send_port_IMU =
    TwoHextoInt(udpData[98 + 216], udpData[98 + 217]);

  deviceInfoFrame.main_internal_number = FourHexToInt(
    udpData[98 + 63], udpData[98 + 64], udpData[98 + 65], udpData[98 + 66]);
  deviceInfoFrame.data_internal_number = FourHexToInt(
    udpData[98 + 67], udpData[98 + 68], udpData[98 + 69], udpData[98 + 70]);

  deviceInfoFrame.main_hardware_version = FourHexToInt(
    udpData[98 + 75], udpData[98 + 76], udpData[98 + 77], udpData[98 + 78]);
  deviceInfoFrame.data_hardware_version = FourHexToInt(
    udpData[98 + 79], udpData[98 + 80], udpData[98 + 81], udpData[98 + 82]);

  deviceInfoFrame.opticalPlateBlocked = TwoHextoInt(udpData[892], udpData[893]);

#ifdef __linux__
  SPDLOG_INFO("data[892] = 0x{:02X}, data[893] = 0x{:02X}, opticalPlateBlocked: {}",
              static_cast<unsigned>(udpData[892]), static_cast<unsigned>(udpData[893]),
              deviceInfoFrame.opticalPlateBlocked);
#endif
  
#ifdef __linux__
  if (!_isLidarReady && (deviceInfoFrame.psVersion != "")) {
    SPDLOG_INFO("MainBoard Version: {}", deviceInfoFrame.psVersion);
    SPDLOG_INFO("DataBoard Version: {}", deviceInfoFrame.plVersion);
    SPDLOG_INFO("Work Mode: {}", _lidar_workmodelist[deviceInfoFrame.workMode]);
    SPDLOG_INFO("SN code: {}", deviceInfoFrame.SNCode);
    SPDLOG_INFO("PCF Protocal Type: {}",
                static_cast<int>(deviceInfoFrame.protocalType));
    SPDLOG_INFO("Local addr: {}, Local gateway:{}, Local subnet mask: {}",
                deviceInfoFrame.local_addr, deviceInfoFrame.local_gateway,
                deviceInfoFrame.local_subnet_mask);
    SPDLOG_INFO("Send addr: {}", deviceInfoFrame.send_addr);
    SPDLOG_INFO("Send port PCF: {}", deviceInfoFrame.send_port_PCF);
    SPDLOG_INFO("Send port DIF: {}", deviceInfoFrame.send_port_DIF);
    SPDLOG_INFO("Send port IMU: {}", deviceInfoFrame.send_port_IMU);
  }
#endif

  // 4. 每帧记录DIF帧的帧号和时间戳
  unsigned int frameSecond =
    FourHexToInt(udpData[40], udpData[41], udpData[42], udpData[43]);
  double frameMicrosecond =
    FourHexToInt(udpData[44], udpData[45], udpData[46], udpData[47]) * 0.1;

  std::ostringstream oss;
  if (t_sec != nullptr && t_usec != nullptr) {
    oss << "Received DIF data, Current frame:" << _nowDIF_count
        << ", DIF Time:" << frameSecond << "." << std::setw(6)
        << std::setfill('0') << frameMicrosecond << " s"
        << ", Received Time From Net:" << *t_sec << "." << std::setw(6)
        << std::setfill('0') << *t_usec
        << ", PackageList Size:" << _packageList.Size();
  }

  std::string info_msg = oss.str();
  // _lidarObserver->OnException(
  //   _lidarInfo,
  //   Exception(TIPS_FRAME_COUNT_DIF,info_msg
  // ));
#ifdef __linux__
  if (auto logger = spdlog::get("tanway")) {
    logger->debug("{}", info_msg);
  }
#endif

  // 5.打印诊断信息
  DecodeDiagImp_TW360(udpData, deviceInfoFrame);

  // 查看是否当前处于正常工作模式下
  if (deviceInfoFrame.workMode != 0 && !_needClearPointCloud) {
    _needClearPointCloud = true;
  }
}
void LidarDevice::DecodeDIFImp_serialport(const char *udpData,
                                          DeviceInfoFrame &deviceInfoFrame, size_t packetLength,
                                          unsigned int *t_sec,
                                          unsigned int *t_usec) {
  if (packetLength != SERIAL_DIF_FRAME_SIZE &&
      !(_lidarType == LT_TW360S_24_ETH && packetLength == S24_ETH_DIF_FRAME_SIZE)) {
    UnifiedLog("TW_ERR", "Invalid DIF packet length.");
    return;
  }

  const unsigned char *data = reinterpret_cast<const unsigned char *>(udpData);

  // for (size_t i = 0; i < 106; i++) {
  //     printf("%02X ", data[i]);  // 大写十六进制，两位补零
  // }
  // printf("\n");

  //  包头 (0-1字节: 0xEE 0xDD)
  deviceInfoFrame.header = TwoHextoInt(data[0], data[1]);

  // 协议版本
  deviceInfoFrame.protocalType = TwoHextoInt(data[2], data[3]);

  // 设备标识与线束类型（byte[5]）
  deviceInfoFrame.deviceType = data[4];
  deviceInfoFrame.ringType = data[5];
  if (UsesS360DeviceProfile(_lidarType)) {
    ApplyRingTypeFromDIF(deviceInfoFrame.ringType);
  }

  //  时间戳
  // 秒：4-9字节 (协议总长6字节，取低4位：6, 7, 8, 9)
  unsigned int frameSecond = FourHexToInt(data[6], data[7], data[8], data[9]);

  // 亚秒：10-13字节 (单位微秒)
  unsigned int frameMicrosecond =
    FourHexToInt(data[10], data[11], data[12], data[13]);

  // DIF数据帧计数 (16-17字节)
  _nowDIF_count = TwoHextoInt(data[16], data[17]);

  // 垂直角度补偿值 (18-19字节)
  if (_lidarType == LT_TW360S_16_serialPort_A2) {
    double verticalOffset =
      SignedTwoHextoInt(udpData[19], udpData[20]) * 0.01;
    if (m_verticalOffset != verticalOffset) {
      m_verticalOffset = verticalOffset;
      // std::cout << "udpData[19]:" << std::hex << (int)(unsigned char)udpData[19] << std::dec << std::endl;
      // std::cout << "udpData[20]:" << std::hex << (int)(unsigned char)udpData[20] << std::dec << std::endl;
      for (int i = 0; i < 16; i++) {
        double vA = m_verticalChannelAngle_TW360[i] + m_verticalOffset;
        m_verticalChannelAngle_TW360S_16_cos_vA_RA[i] = cos(vA * m_calRA);
        m_verticalChannelAngle_TW360S_16_sin_vA_RA[i] = sin(vA * m_calRA);
      }
    }
    // std::cout << "verticalOffset:" << verticalOffset << std::endl;
  }
  if (IsS24BProtocol(_lidarType)) {
    double verticalOffset =
      SignedTwoHextoInt(udpData[19], udpData[20]) * 0.01;
    if (m_verticalOffset != verticalOffset) {
      m_verticalOffset = verticalOffset;
      // std::cout << "udpData[19]:" << std::hex << (int)(unsigned char)udpData[19] << std::dec << std::endl;
      // std::cout << "udpData[20]:" << std::hex << (int)(unsigned char)udpData[20] << std::dec << std::endl;
      for (int i = 0; i < 24; i++) {
        double vA = m_verticalChannelAngle_TW360[i] + m_verticalOffset;
        m_verticalChannelAngle_TW360S_24_cos_vA_RA[i] = cos(vA * m_calRA);
        m_verticalChannelAngle_TW360S_24_sin_vA_RA[i] = sin(vA * m_calRA);
      }
    }
    // std::cout << "verticalOffset:" << verticalOffset << std::endl;
  }

  char version[32] = {'\0'};
  // 主板外部软件版本 (21-24字节)
  snprintf(version, sizeof(version), "%d.%d.%d.%d", data[21], data[22], data[23], data[24]);
  if (strcmp(version, "1.0.0.0") == 0) {
    snprintf(version, sizeof(version), "255.0.0.2");
  }
  deviceInfoFrame.psVersion = version;

  // 数据板外部软件版本 (21-24字节)
  snprintf(version, sizeof(version), "%d.%d.%d.%d", data[21], data[22], data[23], data[24]);
  if (strcmp(version, "1.0.0.0") == 0) {
    snprintf(version, sizeof(version), "255.0.0.2");
  }
  deviceInfoFrame.plVersion = version;

  // 主板内部软件版本 (28-30字节)
  snprintf(version, sizeof(version), "%d.%d.%d", data[25], data[26], data[27]);
  deviceInfoFrame.main_internal_version = version;

  // 数据板内部软件版本 (28-30字节)
  snprintf(version, sizeof(version), "%d.%d.%d", data[28], data[29], data[30]);
  deviceInfoFrame.data_internal_version = version;

  // 硬件版本号：byte31/32 拼成 16 位，T=b[11:8] M=b[7:4] D=b[3:0]
  const uint16_t hwRaw = static_cast<uint16_t>(TwoHextoInt(data[31], data[32]));
  deviceInfoFrame.transceiver_hardware_version = (hwRaw >> 8) & 0x0F;
  deviceInfoFrame.main_hardware_version = (hwRaw >> 4) & 0x0F;
  deviceInfoFrame.data_hardware_version = hwRaw & 0x0F;

  // 工作模式与状态 (33, 34字节)；byte[34] bit0 为 READY
  deviceInfoFrame.workMode = data[33];
  deviceInfoFrame.workStatus = data[34];
  m_TW360Status = (data[34] & 0x01);

  deviceInfoFrame.opticalPlateBlocked = TwoHextoInt(data[44], data[45]);
  
  if (packetLength == S24_ETH_DIF_FRAME_SIZE && _lidarType == LT_TW360S_24_ETH) {
    // 1. 解析SN码
    // SNCode 协议字段固定 21 字节，未用完部分以 0 填充，直接构造会把尾部'\0'存入
    // std::string 造成日志显示乱码
    std::string asciiStr(reinterpret_cast<const char *>(&udpData[152 + 24]), 21);
    // 截断到第一个 \0（如果存在）
    size_t nul_pos = asciiStr.find('\0');
    if (nul_pos != std::string::npos) {
      asciiStr.resize(nul_pos);
    }
    // 去掉尾部空格(有的设备可能以空格补齐)
    while (!asciiStr.empty() && (asciiStr.back() == ' ')) {
      asciiStr.pop_back();
    }
    deviceInfoFrame.SNCode = asciiStr;

    // 2. 解析网络信息
    char _local_addr[16] = {'\0'};
    char _send_addr[16] = {'\0'};
    char _local_gateway[16] = {'\0'};
    char _local_subnet_mask[16] = {'\0'};
    snprintf(_local_addr, sizeof(_local_addr), "%d.%d.%d.%d",
           (unsigned char)udpData[152 + 196], (unsigned char)udpData[152 + 197],
           (unsigned char)udpData[152 + 198], (unsigned char)udpData[152 + 199]);
    deviceInfoFrame.local_addr = _local_addr;

    snprintf(_local_gateway, sizeof(_local_gateway), "%d.%d.%d.%d",
            (unsigned char)udpData[152 + 200], (unsigned char)udpData[152 + 201],
            (unsigned char)udpData[152 + 202], (unsigned char)udpData[152 + 203]);
    deviceInfoFrame.local_gateway = _local_gateway;

    snprintf(_local_subnet_mask, sizeof(_local_subnet_mask), "%d.%d.%d.%d",
            (unsigned char)udpData[152 + 204], (unsigned char)udpData[152 + 205],
            (unsigned char)udpData[152 + 206], (unsigned char)udpData[152 + 207]);
    deviceInfoFrame.local_subnet_mask = _local_subnet_mask;
    
    snprintf(_send_addr, sizeof(_send_addr), "%d.%d.%d.%d",
            (unsigned char)udpData[152 + 208], (unsigned char)udpData[152 + 209],
            (unsigned char)udpData[152 + 210], (unsigned char)udpData[152 + 211]);
    deviceInfoFrame.send_addr = _send_addr;

    deviceInfoFrame.send_port_PCF = TwoHextoInt(udpData[152 + 212], udpData[152 + 213]);
    deviceInfoFrame.send_port_DIF = TwoHextoInt(udpData[152 + 214], udpData[152 + 215]);
    deviceInfoFrame.send_port_IMU = TwoHextoInt(udpData[152 + 216], udpData[152 + 217]);

    // 3. 解析外部参数
    ExtrinsicParams params;
    int startIndex = 152 + 158;
    params.x = SignedTwoHextoInt(udpData[startIndex + 0], udpData[startIndex + 1]) * 0.01;
    params.y = SignedTwoHextoInt(udpData[startIndex + 2], udpData[startIndex + 3]) * 0.01;
    params.z = SignedTwoHextoInt(udpData[startIndex + 4], udpData[startIndex + 5]) * 0.01;
    params.roll = TwoHextoInt(udpData[startIndex + 6], udpData[startIndex + 7]) * 0.1;
    params.pitch = TwoHextoInt(udpData[startIndex + 8], udpData[startIndex + 9]) * 0.1;
    params.yaw = TwoHextoInt(udpData[startIndex + 10], udpData[startIndex + 11]) * 0.1;
    if (m_transformMoveX != params.x || m_transformMoveY != params.y || m_transformMoveZ != params.z) {
      SetXYZTransVec(params.x, params.y, params.z);
    }
    if (m_transformRotateX != params.roll || m_transformRotateY != params.pitch || m_transformRotateZ != params.yaw) {
      // 设置旋转角度,旋转时应用z-y-x（yaw-pith-roll）
      SetXYZRotateAngle(params.roll, params.pitch, params.yaw);
    }
  }

#ifdef __linux__
  SPDLOG_INFO("data[44] = 0x{:02X}, data[45] = 0x{:02X}, opticalPlateBlocked: {}",
              static_cast<unsigned>(data[44]), static_cast<unsigned>(data[45]),
              deviceInfoFrame.opticalPlateBlocked);
#endif

  // 计算DIF时间戳 (单位ms)
  _nowDIFstamp = (uint64_t)frameSecond * 1000 + (frameMicrosecond / 1000);

  if (deviceInfoFrame.workMode == 0 && _last_workmode == 3) {
    // 低功耗模式切换为工作模式后，后续 10 帧 DIF 全量打印诊断项目
    _exceptionCount = 10;
    _detectedException = true;
  }

  DecodeDiagImp_serialPort(udpData, deviceInfoFrame);

  if (!_isLidarReady)
    _DIFstamp_sec = frameSecond;

  // Preserve the full DIF, including the Ethernet parameter table [152, 920).
  // Clear the unused bytes of legacy frames before publishing/caching.
  memset(deviceInfoFrame.privateData, 0, sizeof(deviceInfoFrame.privateData));
  memcpy(deviceInfoFrame.privateData, udpData, packetLength);

  // 计算收到DIF时的本地系统时间
  _receivedDIFstamp = CalNowTime();

  if (!_is_lidar_time && t_sec && t_usec) {
    _lastDIFstamp = static_cast<uint64_t>(*t_sec) * 1000 + (*t_usec / 1000);
    _nowDIFstamp = _receivedDIFstamp;
  }

  {
    std::lock_guard<std::mutex> lock(_mutex);
    _diag_lastFrame = deviceInfoFrame;
  }

  ProcessLidarSpecificLogic(frameSecond);

  if (UsesS360DeviceProfile(_lidarType)) {
    _isLidarReady = _lidarRingProfile.locked && (deviceInfoFrame.psVersion != "") && m_TW360Status;
  } else {
    _isLidarReady = false;
  }
  _last_workmode = deviceInfoFrame.workMode;
  _lastDIF_count = _nowDIF_count;
  _lastDIFstamp = _nowDIFstamp;
}

void LidarDevice::DecodeDiagImp_serialPort(const char *udpData,
                                           DeviceInfoFrame &deviceInfoFrame) {
  DecodeSerialPortDiagnosticValues(udpData, _diag_values);

  const float pcRateHz = _serialPcRateValid ? _serialPcRateHz : 0.f;
  const float motorHz = _diag_values[25];
  bool sdkFrameRateFault = false;
  if (deviceInfoFrame.workMode != 5 && _serialPcRateValid && motorHz > 0.f && IsLidarRingProfileLocked()) {
    const int nominalHz = _lidarRingProfile.frameRateHz;
    const float low = nominalHz * 0.95f;
    const float high = nominalHz * 1.05f;
    sdkFrameRateFault =
      (pcRateHz < low || pcRateHz >= high) && (std::fabs(pcRateHz - motorHz) > 0.5f);
  }

  // 与 TW360 DecodeDiagImp_TW360 对齐：仅输出置位故障，无故障则提示 No diagnostic messages
  bool is_diag_found = false;
  std::ostringstream diag_bits_oss;
  std::ostringstream diag_msgs_oss;
  diag_msgs_oss << "WorkMode: " << _lidar_workmodelist[deviceInfoFrame.workMode]
                << " (" << int(deviceInfoFrame.workMode) << ")"
                << " | Lidar Ready: " << static_cast<int>(m_TW360Status); // 目前S360 dif帧中没有这个字段

  if (_nowDIF_count % 10 == 0) // 每1s打印SDK、主板底板、内部版本号
  {
    diag_msgs_oss << "\nROS SDK: " << _diag_lastFrame.rosSDKVersion
                  << " | MainBoard Version: " << deviceInfoFrame.psVersion
                  << " | DataBoard Version: " << deviceInfoFrame.plVersion
                  << " | Internal Number:"
                  << deviceInfoFrame.main_internal_version << "/"
                  << deviceInfoFrame.data_internal_version;
  }

  diag_bits_oss << "\nDiagnostic bits: ";

  for (int i = 0; i < 4; i++) {
    uint8_t diag_code = udpData[36 + i];
    for (int j = 0; j < 8; j++) {
      int diag_idx = i * 8 + j;
      int diag_out_idx = 31 - diag_idx;
      deviceInfoFrame.diagStatus[diag_out_idx] = 0;

      if (diag_out_idx == 28) {
        deviceInfoFrame.diagValue[28] = pcRateHz;
        diag_bits_oss << (sdkFrameRateFault ? 1 : 0);
        if (sdkFrameRateFault && int(deviceInfoFrame.workMode) != 5) {
          deviceInfoFrame.diagStatus[28] = 1;
          if (!is_diag_found) {
            is_diag_found = true;
            diag_msgs_oss << "\nDiagnostic messages and values:\n";
          }
          const std::string line = DiagnosticMaps::FormatS360DiagLine(
            28, true, pcRateHz);
          if (!line.empty()) {
            diag_msgs_oss << line;
          }
        }
        continue;
      }

      deviceInfoFrame.diagValue[diag_out_idx] = _diag_values[diag_out_idx];
      bool diag_status = (diag_code >> (7 - j)) & 1;
      diag_bits_oss << diag_status;
      if (diag_status && int(deviceInfoFrame.workMode) != 5) {
        deviceInfoFrame.diagStatus[diag_out_idx] = 1;
        if (!is_diag_found) {
          is_diag_found = true;
          diag_msgs_oss << "\nDiagnostic messages and values:\n";
        }
        const std::string line = DiagnosticMaps::FormatS360DiagLine(
          diag_out_idx, true, _diag_values[diag_out_idx]);
        if (!line.empty()) {
          diag_msgs_oss << line;
        }
      }
    }
    diag_bits_oss << " ";
  }

  if (!is_diag_found) {
    diag_msgs_oss << "\nNo diagnostic messages.";
  }

#ifdef __linux__
  SPDLOG_INFO(diag_bits_oss.str());
  SPDLOG_INFO(diag_msgs_oss.str());
#elif _WIN32
  if (_lidarObserver) {
    _lidarObserver->OnDiagLog(diag_bits_oss.str());
    _lidarObserver->OnDiagLog(diag_msgs_oss.str());
  }
#endif
}

void LidarDevice::DecodeDiagImp_TW360(const char *udpData,
                                      DeviceInfoFrame &deviceInfoFrame) {
  DecodeDiagnosticValues(udpData, _diag_values);
  bool is_diag_found = false;

  std::ostringstream diag_bits_oss;
  std::ostringstream diag_msgs_oss;
  diag_msgs_oss << "WorkMode: " << _lidar_workmodelist[deviceInfoFrame.workMode]
                << " (" << int(deviceInfoFrame.workMode) << ")"
                << " | Lidar Ready: " << static_cast<int>(m_TW360Status);

  if (_nowDIF_count % 10 == 0) // 每1s打印SDK、主板底板、内部版本号
  {
    diag_msgs_oss << "\nROS SDK: " << _diag_lastFrame.rosSDKVersion
                  << " | MainBoard Version: " << deviceInfoFrame.psVersion
                  << " | DataBoard Version: " << deviceInfoFrame.plVersion
                  << " | Internal Number:"
                  << deviceInfoFrame.main_internal_number << "/"
                  << deviceInfoFrame.data_internal_number;
  }

  diag_bits_oss << "\nDiagnostic bits: ";

  for (int i = 0; i < 8; i++) {
    uint8_t diag_code = udpData[882 + i];
    for (int j = 0; j < 8; j++) {
      int diag_idx = i * 8 + j;
      int diag_out_idx = 63 - diag_idx;
      deviceInfoFrame.diagValue[diag_out_idx] = _diag_values[diag_out_idx];
      deviceInfoFrame.diagStatus[diag_out_idx] = 0;

      bool diag_status = (diag_code >> (7 - j)) & 1;
      diag_bits_oss << diag_status;
      if (diag_status && int(deviceInfoFrame.workMode) != 5) {
        deviceInfoFrame.diagStatus[diag_out_idx] = 1;
        if (is_diag_found == false) {
          is_diag_found = true;
          diag_msgs_oss << "\nDiagnostic messages and values:\n";
        }

        // [NOTE] if _diag_namelist[diag_out_idx] is "",
        // it means the error with not displayed and only used for internal
        // debug.
        if (_diag_namelist[diag_out_idx] != "") {
          diag_msgs_oss << "  - " << _diag_namelist[diag_out_idx]
                        << " [Value: " << std::fixed << std::setprecision(2)
                        << _diag_values[diag_out_idx] << "]\n";
        }
      }
    }
    diag_bits_oss << " ";
  }

  if (is_diag_found == false) {
    diag_msgs_oss << "\nNo diagnostic messages.";
  }
#ifdef __linux__
  SPDLOG_INFO(diag_bits_oss.str());
  SPDLOG_INFO(diag_msgs_oss.str());
#elif _WIN32
  if (_lidarObserver) {
    _lidarObserver->OnDiagLog(diag_bits_oss.str());
    _lidarObserver->OnDiagLog(diag_msgs_oss.str());
  }
#endif
}

void LidarDevice::DecodeDIFData_Duetto(const char *udpData) {
  // ABC
  int hex8_mirrorA = (unsigned char)udpData[508 + 4 * 14 + 1];
  int hex8_mirrorB = (unsigned char)udpData[508 + 4 * 14 + 2];
  int hex8_mirrorC = (unsigned char)udpData[508 + 4 * 14 + 3];

  double mirrorA = (hex8_mirrorA - 128) * 0.01 + (-4.5);
  double mirrorB = (hex8_mirrorB - 128) * 0.01 + (0);
  double mirrorC = (hex8_mirrorC - 128) * 0.01 + (4.5);

  unsigned int offsetAngle =
    FourHexToInt(udpData[508 + 4 * 30 + 0], udpData[508 + 4 * 30 + 1],
                 udpData[508 + 4 * 30 + 2], udpData[508 + 4 * 30 + 3]);
  double offsetVerAngleL =
    (((int)((offsetAngle >> 9) & 0x000001FF)) - 256) * 0.01 + m_LeftRightMechCoreVerAngleOffset[0];
  double offsetVerAngleR = (((int)(offsetAngle & 0x000001FF)) - 256) * 0.01 + m_LeftRightMechCoreVerAngleOffset[1];

  //
  unsigned short hexMoveAngleL =
    TwoHextoInt(udpData[508 + 4 * 31 + 0], udpData[508 + 4 * 31 + 1]);
  unsigned short hexMoveAngleR =
    TwoHextoInt(udpData[508 + 4 * 31 + 2], udpData[508 + 4 * 31 + 3]);
  double moveAngleL =
    hexMoveAngleL * 0.01 + m_LeftRightMechCoreHorAngleOffset[0];
  double moveAngleR =
    hexMoveAngleR * 0.01 + m_LeftRightMechCoreHorAngleOffset[1];

  // NX NY NZ
  int hexPivotVectorX =
    TwoHextoInt(udpData[508 + 4 * 48 + 0], udpData[508 + 4 * 48 + 1]);
  int hexPivotVectorY =
    TwoHextoInt(udpData[508 + 4 * 48 + 2], udpData[508 + 4 * 48 + 3]);
  int hexPivotVectorZ =
    TwoHextoInt(udpData[508 + 4 * 49 + 2], udpData[508 + 4 * 49 + 3]);
  double pivotVectorX = (hexPivotVectorX - 32768) * 0.0001;
  double pivotVectorY = (hexPivotVectorY - 32768) * 0.0001;
  double pivotVectorZ = (hexPivotVectorZ - 32768) * 0.0001;

  if (!IsEqualityFloat3((mirrorA + m_MirrorVerAngleOffset[0]),
                        m_skewing_duetto_Angle[0])) {
    m_skewing_duetto_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_duetto[0] = sin(m_skewing_duetto_Angle[0] * m_calRA);
    m_skewing_cos_duetto[0] = cos(m_skewing_duetto_Angle[0] * m_calRA);
    // std::cout << "Mirror: A, " << mirrorA << std::endl;
  }
  if (!IsEqualityFloat3((mirrorB + m_MirrorVerAngleOffset[1]),
                        m_skewing_duetto_Angle[1])) {
    m_skewing_duetto_Angle[1] = mirrorB + m_MirrorVerAngleOffset[1];
    m_skewing_sin_duetto[1] = sin(m_skewing_duetto_Angle[1] * m_calRA);
    m_skewing_cos_duetto[1] = cos(m_skewing_duetto_Angle[1] * m_calRA);
    // std::cout << "Mirror: B, " << mirrorB << std::endl;
  }
  if (!IsEqualityFloat3((mirrorC + m_MirrorVerAngleOffset[2]),
                        m_skewing_duetto_Angle[2])) {
    m_skewing_duetto_Angle[2] = mirrorC + m_MirrorVerAngleOffset[2];
    m_skewing_sin_duetto[2] = sin(m_skewing_duetto_Angle[2] * m_calRA);
    m_skewing_cos_duetto[2] = cos(m_skewing_duetto_Angle[2] * m_calRA);
    // std::cout << "Mirror: C, " << mirrorC << std::endl;
  }

  if (!IsEqualityFloat3(moveAngleL, m_leftMoveAngle)) {
    m_leftMoveAngle = moveAngleL;
    m_rotate_duetto_sinL = sin(m_leftMoveAngle * m_calRA); //
    m_rotate_duetto_cosL = cos(m_leftMoveAngle * m_calRA); //
                                                           // std::cout << "MoveAngle: L, " << moveAngleL << std::endl;
  }
  if (!IsEqualityFloat3(moveAngleR, m_rightMoveAngle)) {
    m_rightMoveAngle = moveAngleR;
    m_rotate_duetto_sinR = sin(m_rightMoveAngle * m_calRA); //
    m_rotate_duetto_cosR = cos(m_rightMoveAngle * m_calRA); //
                                                            // std::cout << "MoveAngle: R, " << moveAngleR << std::endl;
  }

  if (!IsEqualityFloat5(pivotVectorX, duettoPivotVector[0])) {
    duettoPivotVector[0] = pivotVectorX;
    // std::cout << "PivotVector: X, " << pivotVectorX << std::endl;
  }
  if (!IsEqualityFloat5(pivotVectorY, duettoPivotVector[1])) {
    duettoPivotVector[1] = pivotVectorY;
    // std::cout << "PivotVector: Y, " << pivotVectorY << std::endl;
  }
  if (!IsEqualityFloat5(pivotVectorZ, duettoPivotVector[2])) {
    duettoPivotVector[2] = pivotVectorZ;
    // std::cout << "PivotVector: Z, " << pivotVectorZ << std::endl;
  }

  if ((!IsEqualityFloat3(offsetVerAngleL, m_offsetVerAngleL)) || (!IsEqualityFloat3(offsetVerAngleR, m_offsetVerAngleR))) {
    m_offsetVerAngleL = offsetVerAngleL;
    m_offsetVerAngleR = offsetVerAngleR;

    SetDuettoVerticalAngleType(0, m_offsetVerAngleL, m_offsetVerAngleR);
  }

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeIMUData(const char *udpData) {
  IMUData imu_data;

  // time
  unsigned int t_sec =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double t_usec =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;

  imu_data.stamp = (uint64_t)((uint64_t)(t_sec) * 1000 * 1000 + t_usec);

  // status calibrate
  unsigned char hex_status = udpData[35];
  hex_status = hex_status << 7;
  unsigned short leftOrRight = hex_status >> 7;
  imu_data.calibrate = (0 == leftOrRight) ? false : true;

  // temperature
  imu_data.temperature =
    (float)((TwoHextoInt(udpData[36], udpData[37]) - 32768) * (1.0 / 256));

  // angular velocity
  imu_data.angular_velocity[0] =
    (float)((TwoHextoInt(udpData[38], udpData[39]) - 32768) * 0.0005);
  imu_data.angular_velocity[1] =
    (float)((TwoHextoInt(udpData[40], udpData[41]) - 32768) * 0.0005);
  imu_data.angular_velocity[2] =
    (float)((TwoHextoInt(udpData[42], udpData[43]) - 32768) * 0.0005);

  // linear acceleration
  imu_data.linear_acceleration[0] =
    (float)((TwoHextoInt(udpData[44], udpData[45]) - 32768) * 0.0002);
  imu_data.linear_acceleration[1] =
    (float)((TwoHextoInt(udpData[46], udpData[47]) - 32768) * 0.0002);
  imu_data.linear_acceleration[2] =
    (float)((TwoHextoInt(udpData[48], udpData[49]) - 32768) * 0.0002);

  imu_data.gyro_noise =
    FourHexToFloat(udpData[50], udpData[51], udpData[52], udpData[53]);
  imu_data.gyro_bias =
    FourHexToFloat(udpData[54], udpData[55], udpData[56], udpData[57]);

  imu_data.accel_noise =
    FourHexToFloat(udpData[58], udpData[59], udpData[60], udpData[61]);
  imu_data.accel_bias =
    FourHexToFloat(udpData[62], udpData[63], udpData[64], udpData[65]);

  _lidarObserver->OnIMU(_lidarInfo, imu_data);
}

void LidarDevice::DecodeIMUData_Scope_G(const char *udpData,
                                        unsigned int *t_sec,
                                        unsigned int *t_usec) {
  IMUData imu_data;

  // time
  unsigned int frameSecond =
    FourHexToInt(udpData[13], udpData[14], udpData[15], udpData[16]);
  double frameMicrosecond =
    FourHexToInt(udpData[17], udpData[18], udpData[19], udpData[20]) * 0.1;
  if (_is_lidar_time) {
    imu_data.stamp =
      (uint64_t)((uint64_t)(frameSecond) * 1000 * 1000 + frameMicrosecond);
  } else {
    imu_data.stamp = (uint64_t)((uint64_t)(*t_sec) * 1000 * 1000 + *t_usec);
  }

  // gyro_factor 角速度系数
  int gyro_factor = udpData[32];
  // 根据gyro_factor选择正确的转换系数
  float gyro_scale = gyro_factor < 8 ? gyro_scale_table[gyro_factor] : 1.0f;
  // angular velocity
  imu_data.angular_velocity[0] =
    (float)((SignedTwoHextoInt(udpData[33], udpData[34])) * gyro_scale * m_calRA); // °/s转换为rad/s
  imu_data.angular_velocity[1] =
    (float)((SignedTwoHextoInt(udpData[35], udpData[36])) * gyro_scale * m_calRA);
  imu_data.angular_velocity[2] =
    (float)((SignedTwoHextoInt(udpData[37], udpData[38])) * gyro_scale * m_calRA);

  // accel_factor加速度系数
  int accel_factor = udpData[39];
  float accel_scale = accel_factor < 4 ? accel_scale_table[accel_factor] : 1.0f;
  // linear acceleration

  if (_calGToMs2) {
    imu_data.linear_acceleration[0] =
      (float)((SignedTwoHextoInt(udpData[40], udpData[41])) * accel_scale * m_calGToMs2);
    imu_data.linear_acceleration[1] =
      (float)((SignedTwoHextoInt(udpData[42], udpData[43])) * accel_scale * m_calGToMs2);
    imu_data.linear_acceleration[2] =
      (float)((SignedTwoHextoInt(udpData[44], udpData[45])) * accel_scale * m_calGToMs2);
  } else {
    imu_data.linear_acceleration[0] =
      (float)((SignedTwoHextoInt(udpData[40], udpData[41])) * accel_scale);
    imu_data.linear_acceleration[1] =
      (float)((SignedTwoHextoInt(udpData[42], udpData[43])) * accel_scale);
    imu_data.linear_acceleration[2] =
      (float)((SignedTwoHextoInt(udpData[44], udpData[45])) * accel_scale);
  }

  _lidarObserver->OnIMU(_lidarInfo, imu_data);
}

void LidarDevice::DecodeIMUData_TW360(const char *udpData, unsigned int *t_sec,
                                      unsigned int *t_usec) {
  IMUData imu_data;

  // time
  unsigned int frameSecond =
    FourHexToInt(udpData[10], udpData[11], udpData[12], udpData[13]);
  double frameMicrosecond =
    FourHexToInt(udpData[14], udpData[15], udpData[16], udpData[17]) * 0.1;
  if (_is_lidar_time) {
    imu_data.stamp =
      (uint64_t)((uint64_t)(frameSecond) * 1000 * 1000 + frameMicrosecond);
  } else {
    imu_data.stamp = (uint64_t)((uint64_t)(*t_sec) * 1000 * 1000 + *t_usec);
  }

  // std::cout<<"imu_data.stamp"<<imu_data.stamp<<std::endl;

  // gyro_factor 角速度系数
  int gyro_factor = udpData[18];
  // 根据gyro_factor选择正确的转换系数
  float gyro_scale = gyro_factor < 8 ? gyro_scale_table[gyro_factor] : 1.0f;
  // angular velocity
  imu_data.angular_velocity[0] =
    (float)((SignedTwoHextoInt(udpData[19], udpData[20])) * gyro_scale * m_calRA); // °/s转换为rad/s
  imu_data.angular_velocity[1] =
    (float)((SignedTwoHextoInt(udpData[21], udpData[22])) * gyro_scale * m_calRA);
  imu_data.angular_velocity[2] =
    (float)((SignedTwoHextoInt(udpData[23], udpData[24])) * gyro_scale * m_calRA);

  // accel_factor加速度系数
  int accel_factor = udpData[25];
  float accel_scale = accel_factor < 4 ? accel_scale_table[accel_factor] : 1.0f;
  // linear acceleration
  if (_calGToMs2) {
    imu_data.linear_acceleration[0] =
      (float)((SignedTwoHextoInt(udpData[26], udpData[27])) * accel_scale * m_calGToMs2);
    imu_data.linear_acceleration[1] =
      (float)((SignedTwoHextoInt(udpData[28], udpData[29])) * accel_scale * m_calGToMs2);
    imu_data.linear_acceleration[2] =
      (float)((SignedTwoHextoInt(udpData[30], udpData[31])) * accel_scale * m_calGToMs2);
  } else {
    imu_data.linear_acceleration[0] =
      (float)((SignedTwoHextoInt(udpData[26], udpData[27])) * accel_scale);
    imu_data.linear_acceleration[1] =
      (float)((SignedTwoHextoInt(udpData[28], udpData[29])) * accel_scale);
    imu_data.linear_acceleration[2] =
      (float)((SignedTwoHextoInt(udpData[30], udpData[31])) * accel_scale);
  }

  _lidarObserver->OnIMU(_lidarInfo, imu_data);
}

void LidarDevice::DecodeDIFData_Tensor48(const char *udpData) {
  _lidarTypeFromDIF = (unsigned int)(udpData[11]);
  // ABC
  int hex8_mirrorA = (unsigned char)udpData[508 + 4 * 14 + 1];
  int hex8_mirrorB = (unsigned char)udpData[508 + 4 * 14 + 2];
  int hex8_mirrorC = (unsigned char)udpData[508 + 4 * 14 + 3];

  float mirrorA = (hex8_mirrorA - 128) * 0.01 + (-4.5);
  float mirrorB = (hex8_mirrorB - 128) * 0.01 + (0);
  float mirrorC = (hex8_mirrorC - 128) * 0.01 + (4.5);

  if (!IsEqualityFloat3(mirrorA + m_MirrorVerAngleOffset[0],
                        m_skewing_tsp48_Angle[0])) {
    m_skewing_tsp48_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_tsp48[0] = sin(m_skewing_tsp48_Angle[0] * m_calRA);
    m_skewing_cos_tsp48[0] = cos(m_skewing_tsp48_Angle[0] * m_calRA);
    // std::cout << "Tensor48-Polar Mirror: A, " << mirrorA << std::endl;
  }
  if (!IsEqualityFloat3(mirrorB + m_MirrorVerAngleOffset[1],
                        m_skewing_tsp48_Angle[1])) {
    m_skewing_tsp48_Angle[1] = mirrorB + m_MirrorVerAngleOffset[1];
    m_skewing_sin_tsp48[1] = sin(m_skewing_tsp48_Angle[1] * m_calRA);
    m_skewing_cos_tsp48[1] = cos(m_skewing_tsp48_Angle[1] * m_calRA);
    // std::cout << "Tensor48-Polar Mirror: B, " << mirrorB << std::endl;
  }
  if (!IsEqualityFloat3(mirrorC + m_MirrorVerAngleOffset[2],
                        m_skewing_tsp48_Angle[2])) {
    m_skewing_tsp48_Angle[2] = mirrorC + m_MirrorVerAngleOffset[2];
    m_skewing_sin_tsp48[2] = sin(m_skewing_tsp48_Angle[2] * m_calRA);
    m_skewing_cos_tsp48[2] = cos(m_skewing_tsp48_Angle[2] * m_calRA);
    // std::cout << "Tensor48-Polar Mirror: C, " << mirrorC << std::endl;
  }
  PCF_type = (udpData[31] & 0xF0) >> 4;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_Scope256(const char *udpData) {
  _lidarTypeFromDIF = (unsigned int)(udpData[11]);
  int diftype = udpData[31];

  if (diftype == 0) {
    // beta
    unsigned int offsetAngle =
      FourHexToInt(udpData[508 + 4 * 30 + 0], udpData[508 + 4 * 30 + 1],
                   udpData[508 + 4 * 30 + 2], udpData[508 + 4 * 30 + 3]);
    double offsetVerAngleL =
      (((int)((offsetAngle >> 9) & 0x000001FF)) - 256) * 0.01;
    double offsetVerAngleR = (((int)(offsetAngle & 0x000001FF)) - 256) * 0.01;

    // gamma
    unsigned int moveAngle =
      FourHexToInt(udpData[508 + 4 * 31 + 0], udpData[508 + 4 * 31 + 1],
                   udpData[508 + 4 * 31 + 2], udpData[508 + 4 * 31 + 3]);
    double moveAngleL = 180 - (((int)((moveAngle >> 10) & 0x000003FF))) * 0.020833 + m_LeftRightMechCoreHorAngleOffset[0];
    double moveAngleR = (((int)(moveAngle & 0x000003FF))) * 0.020833 + m_LeftRightMechCoreHorAngleOffset[1];

    // ABC
    double mirrorABCAmend[3] = {
      (((int)((unsigned char)udpData[508 + 4 * 14 + 1])) - 128) * 0.01,
      (((int)((unsigned char)udpData[508 + 4 * 14 + 2])) - 128) * 0.01,
      (((int)((unsigned char)udpData[508 + 4 * 14 + 3])) - 128) * 0.01,
    };

    if (!IsEqualityFloat3(moveAngleL, m_scp256MoveAngleL) || !IsEqualityFloat3(moveAngleR, m_scp256MoveAngleR)) {
      m_scp256MoveAngleL = moveAngleL;
      m_scp256MoveAngleR = moveAngleR;

      // std::cout << "Scope256,MoveAngle: " << m_scp256MoveAngleL << "," <<
      // m_scp256MoveAngleR << std::endl;
      m_rotate_scp256L_sin = sin(m_scp256MoveAngleL * m_calRA);
      m_rotate_scp256L_cos = cos(m_scp256MoveAngleL * m_calRA);
      m_rotate_scp256R_sin = sin(m_scp256MoveAngleR * m_calRA);
      m_rotate_scp256R_cos = cos(m_scp256MoveAngleR * m_calRA);
    }

    for (int i = 0; i < 3; i++) {
      if (!IsEqualityFloat3(mirrorABCAmend[i] + m_MirrorVerAngleOffset[i],
                            m_scp256MirrorABCAmend[i])) {
        m_scp256MirrorABCAmend[i] =
          mirrorABCAmend[i] + m_MirrorVerAngleOffset[i];

        // std::cout << "Scope256,Mirror: " << i << "," <<
        // m_scp256MirrorABCAmend[i] << std::endl;

        m_skewing_sin_scp256[i] = sin(m_scp256MirrorABCAmend[i] * m_calRA);
        m_skewing_cos_scp256[i] = cos(m_scp256MirrorABCAmend[i] * m_calRA);
      }
    }

    // 应用参数：机芯竖直偏移角度
    if ((!IsEqualityFloat3(offsetVerAngleL + m_LeftRightMechCoreVerAngleOffset[0],
                           m_scp256OffsetVerAngleL))
        || (!IsEqualityFloat3(offsetVerAngleR + m_LeftRightMechCoreVerAngleOffset[1],
                              m_scp256OffsetVerAngleR))) {
      m_scp256OffsetVerAngleL =
        offsetVerAngleL + m_LeftRightMechCoreVerAngleOffset[0];
      m_scp256OffsetVerAngleR =
        offsetVerAngleR + m_LeftRightMechCoreVerAngleOffset[1];

      // std::cout << "Scope256,OffsetVerticalAngle: " <<
      // m_scp256OffsetVerAngleL << "," << m_scp256OffsetVerAngleR <<
      // std::endl;

      // Scope256
      for (int i = 0; i < 64; i++) // 每通道对应出射光线与水平方向夹角
      {
        double vA_L =
          m_verticalChannelsAngle_SCP256L[i] + m_scp256OffsetVerAngleL;
        m_verticalChannelAngle_scp256L_sin_vA_RA[i] = sin(vA_L * m_calRA);
        m_verticalChannelAngle_scp256L_cos_vA_RA[i] = cos(vA_L * m_calRA);

        double vA_R =
          m_verticalChannelsAngle_SCP256R[i] + m_scp256OffsetVerAngleR;
        m_verticalChannelAngle_scp256R_sin_vA_RA[i] = sin(vA_R * m_calRA);
        m_verticalChannelAngle_scp256R_cos_vA_RA[i] = cos(vA_R * m_calRA);
      }
    }

    m_scope256LaserVersion = udpData[508 + 243] & 0x0f;
    m_scope256PLAngleCorrectFlag = (udpData[508 + 52] & 0x10) >> 4;

    for (int i = 0; i < 4; i++) {
      m_Scope256LeftLaserOffset[3 - i] = udpData[508 + 232 + i] / 6.0 - 3.0;
      m_Scope256RightLaserOffset[3 - i] = udpData[508 + 236 + i] / 6.0 - 3.0;
    }

    DeviceInfoFrame deviceInfoFrame;
    DecodeDIFImp(udpData, deviceInfoFrame);

    _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
  }
}

void LidarDevice::DecodeDIFData_FocusB1(const char *udpData) {
  DeviceInfoFrame deviceInfoFrame;
  bool _set_time_windows =
    (udpData[508 + 44] >> 1) & 0x01; // 读取是否网页开启了time window模式,(udpData[508 + 44] & 0x02 )>>1
  //_frame_interval = udpData[];  //读取分帧间隔
  if (_set_time_windows && _use_time_windows)
    _enable_time_windows = true;
  else if (_set_time_windows != _use_time_windows)
    ReportException(Exception(ERR_TIME_WINDOW,
                              "Enable time window mode failed!")); // 报故障

  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_FocusB2(const char *udpData) {
  // 计算ABC面转镜俯仰角（δ）
  double mirrorABCAmend[3] = {0};
  double mirrorABCOffset[3] = {0.3, 0.2, 0.1};

  bool _set_time_windows =
    (udpData[508 + 44] >> 1) & 0x01; // 读取是否网页开启了time window模式,(udpData[508 + 44] & 0x02 )>>1
  //_frame_interval = udpData[];  //读取分帧间隔
  if (_set_time_windows && _use_time_windows)
    _enable_time_windows = true;
  else if (_set_time_windows != _use_time_windows)
    ReportException(Exception(ERR_TIME_WINDOW,
                              "Enable time window mode failed!")); // 报故障

  for (int i = 0; i < 3; i++) {
    // 提前UDP中的三个面的偏移角度
    unsigned char hexACount = udpData[508 + 4 * 14 + (i + 1)];
    hexACount = hexACount << 4;
    unsigned short uACount = hexACount >> 4;
    // A面：δ = K * 0.04 - 0.3
    // B面：δ = K * 0.04 - 0.2
    // C面：δ = K * 0.04 - 0.1
    mirrorABCAmend[i] = uACount * 0.04 - mirrorABCOffset[i];
  }

  for (int i = 0; i < 3; i++) {
    m_FocusB2MirrorABCAmend[i] = mirrorABCAmend[i] + m_MirrorVerAngleOffset[i];
    // 计算sinδ和cosδ
    m_skewing_sin_FocusB2[i] = sin(m_FocusB2MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_FocusB2[i] = cos(m_FocusB2MirrorABCAmend[i] * m_calRA);
  }

  m_tempoA4UserMode = (udpData[31] >> 4) == 0;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  unsigned char high = udpData[508 + 180 + 1] & 0x7f;

  _encoding_interval = high * 10 * 1.5;

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_FocusT(const char *udpData) {
  // 计算ABC面转镜俯仰角（δ）

  double mirrorABCAmend[3] = {0};
  // double mirrorABCOffset = 0.2;

  int base = 508 + 4 * 14 + 3; // 倒序计算，先计算C镜面
  for (int i = 0; i < 3; i++) {
    // 每个面占用连续的10位，计算起始位: i=0→0, i=1→10, i=2→20
    int start_bit = i * 10;

    // 计算起始字节偏移和位偏移
    int byte_offset = start_bit / 8; // 确定起始所在的字节位置,0,1,2
    int bit_offset = start_bit % 8;  // 确定位偏移,0,2,4

    // 合并两个连续的字节数据
    unsigned short merged_value =
      ((unsigned char)(udpData[base - byte_offset - 1])
       << 8)
      |                                           // 高字节左移8位
      (unsigned char)udpData[base - byte_offset]; // // 低字节补在末尾
    // 截取目标10位
    merged_value = (merged_value >> (bit_offset)) & 0x3FF; // 右移后，保留低10位

    // 计算修正量 δ = (K-300)*0.001
    mirrorABCAmend[2 - i] = (merged_value - 300) * 0.001;
  }

  for (int i = 0; i < 3; i++) {
    m_FocusTMirrorABCAmend[i] = mirrorABCAmend[i] + m_MirrorVerAngleOffset[i];
    // 计算sinδ和cosδ
    m_skewing_sin_FocusT[i] = sin(m_FocusTMirrorABCAmend[i] * m_calRA);
    m_skewing_cos_FocusT[i] = cos(m_FocusTMirrorABCAmend[i] * m_calRA);
  }

  // m_tempoA4UserMode = (udpData[31] >> 4) == 0;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_Scope128(const char *udpData, unsigned int *sec,
                                     unsigned int *usec) {
  _lidarTypeFromDIF = (unsigned int)(udpData[11]);
  // ABC
  int hex8_mirrorA = (unsigned char)udpData[508 + 4 * 14 + 1];
  int hex8_mirrorB = (unsigned char)udpData[508 + 4 * 14 + 2];
  int hex8_mirrorC = (unsigned char)udpData[508 + 4 * 14 + 3];

  // 提取该字节的高4位（第4位到第7位）,将结果右移4位便于读取,β角标志位
  int scp128BetaAnglePS = (udpData[750] & 0xF0) >> 4;

  if (scp128BetaAnglePS != m_scp128BetaAnglePS) {
    for (int i = 0; i < 32; i++) {
      if (scp128BetaAnglePS == 1) {
        m_verticalChannelsAngle_SCP128P[i] =
          m_verticalChannelsAngle_SCP128P_v2[i];
        m_verticalChannelsAngle_SCP128N[i] =
          m_verticalChannelsAngle_SCP128N_v2[i];
      } else if (scp128BetaAnglePS == 0) {
        m_verticalChannelsAngle_SCP128P[i] =
          m_verticalChannelsAngle_SCP128P_v1[i];
        m_verticalChannelsAngle_SCP128N[i] =
          m_verticalChannelsAngle_SCP128N_v1[i];
      }
      double vA_P = m_verticalChannelsAngle_SCP128P[i];
      m_verticalChannelAngle_scp128P_sin_vA_RA[i] = sin(vA_P * m_calRA);
      m_verticalChannelAngle_scp128P_cos_vA_RA[i] = cos(vA_P * m_calRA);
      double vA_N = m_verticalChannelsAngle_SCP128N[i];
      m_verticalChannelAngle_scp128N_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scp128N_cos_vA_RA[i] = cos(vA_N * m_calRA);

      double vAG_P = m_verticalChannelsAngle_SCPG_P[i];
      m_verticalChannelAngle_scpGP_sin_vA_RA[i] = sin(vAG_P * m_calRA);
      m_verticalChannelAngle_scpGP_cos_vA_RA[i] = cos(vAG_P * m_calRA);
      double vAG_N = m_verticalChannelsAngle_SCPG_N[i];
      m_verticalChannelAngle_scpGN_sin_vA_RA[i] = sin(vAG_N * m_calRA);
      m_verticalChannelAngle_scpGN_cos_vA_RA[i] = cos(vAG_N * m_calRA);
    }
    m_scp128BetaAnglePS = scp128BetaAnglePS;
  }
  float mirrorA = (hex8_mirrorA - 128) * 0.01;
  float mirrorB = (hex8_mirrorB - 128) * 0.01;
  float mirrorC = (hex8_mirrorC - 128) * 0.01;

  if (!IsEqualityFloat3(mirrorA + m_MirrorVerAngleOffset[0],
                        m_skewing_scope128_Angle[0])) {
    m_skewing_scope128_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_scope128[0] = sin(m_skewing_scope128_Angle[0] * m_calRA);
    m_skewing_cos_scope128[0] = cos(m_skewing_scope128_Angle[0] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorB + m_MirrorVerAngleOffset[1],
                        m_skewing_scope128_Angle[1])) {
    m_skewing_scope128_Angle[1] = mirrorB + m_MirrorVerAngleOffset[1];
    m_skewing_sin_scope128[1] = sin(m_skewing_scope128_Angle[1] * m_calRA);
    m_skewing_cos_scope128[1] = cos(m_skewing_scope128_Angle[1] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorC + m_MirrorVerAngleOffset[2],
                        m_skewing_scope128_Angle[2])) {
    m_skewing_scope128_Angle[2] = mirrorC + m_MirrorVerAngleOffset[2];
    m_skewing_sin_scope128[2] = sin(m_skewing_scope128_Angle[2] * m_calRA);
    m_skewing_cos_scope128[2] = cos(m_skewing_scope128_Angle[2] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorA + m_MirrorVerAngleOffset[0],
                        m_skewing_scopeG_Angle[0])) {
    m_skewing_scopeG_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_scopeG[0] = sin(m_skewing_scopeG_Angle[0] * m_calRA);
    m_skewing_cos_scopeG[0] = cos(m_skewing_scopeG_Angle[0] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorB + m_MirrorVerAngleOffset[1],
                        m_skewing_scopeG_Angle[1])) {
    m_skewing_scopeG_Angle[1] = mirrorB + m_MirrorVerAngleOffset[1];
    m_skewing_sin_scopeG[1] = sin(m_skewing_scopeG_Angle[1] * m_calRA);
    m_skewing_cos_scopeG[1] = cos(m_skewing_scopeG_Angle[1] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorC + m_MirrorVerAngleOffset[2],
                        m_skewing_scopeG_Angle[2])) {
    m_skewing_scopeG_Angle[2] = mirrorC + m_MirrorVerAngleOffset[2];
    m_skewing_sin_scopeG[2] = sin(m_skewing_scopeG_Angle[2] * m_calRA);
    m_skewing_cos_scopeG[2] = cos(m_skewing_scopeG_Angle[2] * m_calRA);
  }

  for (int i = 0; i < 4; i++) {
    m_Scope128PosLaserOffset[3 - i] = udpData[508 + 0xE8 + i] / 6.0 - 3.0;
    m_Scope128NegLaserOffset[3 - i] = udpData[508 + 0xEC + i] / 6.0 - 3.0;

    m_ScopeGPosLaserOffset[3 - i] = udpData[508 + 0xE8 + i] / 6.0 - 3.0;
    m_ScopeGNegLaserOffset[3 - i] = udpData[508 + 0xEC + i] / 6.0 - 3.0;
  }

  double scope128NegBetaAngleOffset =
    ((((unsigned char)udpData[508 + 0x7A] << 8) | (unsigned char)udpData[508 + 0x7B]) & 0x01ff) * 0.01 - 2.56;

  double scope128PosBetaAngleOffset =
    (((((unsigned char)udpData[508 + 0x79] << 8) | (unsigned char)udpData[508 + 0x7A]) >> 1) & 0x01ff) * 0.01 - 2.56;

  if (scope128NegBetaAngleOffset != m_Scope128NegBetaAngleOffset) {
    for (int i = 0; i < 32; i++) {
      double vA_N =
        m_verticalChannelsAngle_SCP128N[i] + scope128NegBetaAngleOffset;
      m_verticalChannelAngle_scp128N_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scp128N_cos_vA_RA[i] = cos(vA_N * m_calRA);

      m_verticalChannelAngle_scpGN_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scpGN_cos_vA_RA[i] = cos(vA_N * m_calRA);
    }

    m_Scope128NegBetaAngleOffset = scope128NegBetaAngleOffset;
  }

  if (scope128PosBetaAngleOffset != m_Scope128PosBetaAngleOffset) {
    for (int i = 0; i < 32; i++) {
      double vA_N =
        m_verticalChannelsAngle_SCP128P[i] + scope128PosBetaAngleOffset;
      m_verticalChannelAngle_scp128P_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scp128P_cos_vA_RA[i] = cos(vA_N * m_calRA);

      m_verticalChannelAngle_scpGP_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scpGP_cos_vA_RA[i] = cos(vA_N * m_calRA);
    }

    m_Scope128PosBetaAngleOffset = scope128PosBetaAngleOffset;
  }

  m_negtive_back_startAngle =
    TwoHextoInt(udpData[508 + 0xB2], udpData[508 + 0xB3]) * 0.01 - 1.0; // 由于pl计算误差，左右各扩充1°
  m_negtive_back_endAngle =
    TwoHextoInt(udpData[508 + 0xB6], udpData[508 + 0xB7]) * 0.01 + 1.0;
  m_positive_back_startAngle =
    TwoHextoInt(udpData[508 + 0xBA], udpData[508 + 0xBB]) * 0.01 - 1.0;
  m_positive_back_endAngle =
    TwoHextoInt(udpData[508 + 0xBE], udpData[508 + 0xBF]) * 0.01 + 1.0;

  PCF_type = (udpData[31] & 0xF0) >> 4;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame, sec, usec);
  ExtrinsicParams params;
  if (_lidarInfo.lidarID == 0)
    ParseLidarExtrinsicParams(params, udpData, 764);
  else if (_lidarInfo.lidarID == 1)
    ParseLidarExtrinsicParams(params, udpData, 788);

  if (m_transformMoveX != params.x || m_transformMoveY != params.y || m_transformMoveZ != params.z) {
    SetXYZTransVec(params.x, params.y, params.z);
  }
  if (m_transformRotateX != params.roll || m_transformRotateY != params.pitch || m_transformRotateZ != params.yaw) {
    // 设置旋转角度,旋转时应用z-y-x（yaw-pith-roll）
    SetXYZRotateAngle(params.roll, params.pitch, params.yaw);
  }
  PublishScopeDIF(deviceInfoFrame);
}

void LidarDevice::PublishScopeDIF(const DeviceInfoFrame &deviceInfoFrame) {
  if (_scopeAutoDetect && _scopeDeviceType == -1)
    return;

  // privateData 保留原始 DIF 字节，不进行协议重组。
  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_TempoA4(const char *udpData) {
  // 计算ABC面转镜俯仰角（δ）
  double mirrorABCAmend[3] = {0};
  double mirrorABCOffset[3] = {0.3, 0.2, 0.1};

  for (int i = 0; i < 3; i++) {
    // 提前UDP中的三个面的偏移角度
    unsigned char hexACount = udpData[508 + 4 * 14 + (i + 1)];
    hexACount = hexACount << 4;
    unsigned short uACount = hexACount >> 4;
    // A面：δ = K * 0.04 - 0.3
    // B面：δ = K * 0.04 - 0.2
    // C面：δ = K * 0.04 - 0.1
    mirrorABCAmend[i] = uACount * 0.04 - mirrorABCOffset[i];
  }

  for (int i = 0; i < 3; i++) {
    m_tempoA4MirrorABCAmend[i] = mirrorABCAmend[i] + m_MirrorVerAngleOffset[i];
    // 计算sinδ和cosδ
    m_skewing_sin_tempoA4[i] = sin(m_tempoA4MirrorABCAmend[i] * m_calRA);
    m_skewing_cos_tempoA4[i] = cos(m_tempoA4MirrorABCAmend[i] * m_calRA);
  }

  m_tempoA4UserMode = (udpData[31] >> 4) == 0;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_TW360(const char *udpData, unsigned int *sec,
                                      unsigned int *usec) {
  // 从excel表中的152和154位置读取R和z
  // m_R_TW360 = TwoHextoInt(udpData[98 + 152], udpData[98 + 153]) * 0.001;
  // m_Z_TW360 = TwoHextoInt(udpData[98 + 154], udpData[98 + 155]) * 0.001;

  // 从158-168位置读取外参
  double extrinsic_x =
    SignedTwoHextoInt(udpData[98 + 158], udpData[98 + 159]) * 0.01;
  double extrinsic_y =
    SignedTwoHextoInt(udpData[98 + 160], udpData[98 + 161]) * 0.01;
  double extrinsic_z =
    SignedTwoHextoInt(udpData[98 + 162], udpData[98 + 163]) * 0.01;
  double extrinsic_roll =
    TwoHextoInt(udpData[98 + 164], udpData[98 + 165]) * 0.1;
  double extrinsic_pitch =
    TwoHextoInt(udpData[98 + 166], udpData[98 + 167]) * 0.1;
  double extrinsic_yaw =
    TwoHextoInt(udpData[98 + 168], udpData[98 + 169]) * 0.1;
  if (m_transformMoveX != extrinsic_x || m_transformMoveY != extrinsic_y || m_transformMoveZ != extrinsic_z) {
    SetXYZTransVec(extrinsic_x, extrinsic_y, extrinsic_z);
  }
  if (m_transformRotateX != extrinsic_roll || m_transformRotateY != extrinsic_pitch || m_transformRotateZ != extrinsic_yaw) {
    // 设置旋转角度,旋转时应用z-y-x（yaw-pith-roll）
    SetXYZRotateAngle(extrinsic_roll, extrinsic_pitch, extrinsic_yaw);
  }
  const int channelNumber = [this](uint8_t raw) {
    if (_lidarType == LT_TW360_96)
      return 96;
    switch (raw & 0x0F) { // 保留低4位
    case 1:
      return 96;
    case 2:
      return 196;
    default:
      return 48; // case 0和其他情况
    }
  }(udpData[98 + 266]);

  if (m_channelNumber != channelNumber) {
    m_channelNumber = channelNumber;
  }
  const int verticalType = udpData[98 + 265] & 0x0F; // 保留低4位

  if (_lidarType == LT_TW360_96) {
    m_channelNumber = 96;
    m_laser_blockSize = m_channelNumber / m_laserBlock;
  }

  if (m_verticalType != verticalType) {
    m_verticalType = verticalType;
    if (_lidarType == LT_TW360_96) {
      for (int i = 0; i < 96; i++) {
        m_verticalChannelAngle_TW360[i] = m_verticalChannelAngle_TW360_96[i];
        double vA = m_verticalChannelAngle_TW360[i];
        m_verticalChannelAngle_TW360_96_cos_vA_RA[i] = cos(vA * m_calRA);
        m_verticalChannelAngle_TW360_96_sin_vA_RA[i] = sin(vA * m_calRA);
      }
    } else {
      // 使用指针数组避免重复的switch-case
      const float *angleTables[] = {
        m_verticalChannelAngle_TW360_47deg, // case 0
        m_verticalChannelAngle_TW360_50deg, // case 1
        m_verticalChannelAngle_TW360_90deg  // case 2
      };
      // 目前之支持47和50度的FOV，所以限定了verticalType<2
      if (m_channelNumber == 48 && verticalType < 2) {
        const float *srcTable = angleTables[verticalType];
        if (srcTable && m_verticalChannelAngle_TW360) {
          std::copy(srcTable, srcTable + m_channelNumber,
                    m_verticalChannelAngle_TW360);
          for (int i = 0; i < m_channelNumber; i++) {
            double vA = m_verticalChannelAngle_TW360[i];
            m_verticalChannelAngle_TW360_cos_vA_RA[i] = cos(vA * m_calRA);

            m_verticalChannelAngle_TW360_sin_vA_RA[i] = sin(vA * m_calRA);
          }
        }
      }
    }
  }

  // 从excel表中的261读取vertical_angle_compensation，有负数情况
  double verticalOffset =
    SignedTwoHextoInt(udpData[98 + 261], udpData[98 + 262]) * 0.01;
  if (m_verticalOffset != verticalOffset) {
    m_verticalOffset = verticalOffset;
    if (_lidarType == LT_TW360_96) {
      for (int i = 0; i < 96; i++) {
        double vA = m_verticalChannelAngle_TW360[i] + m_verticalOffset;
        m_verticalChannelAngle_TW360_96_cos_vA_RA[i] = cos(vA * m_calRA);
        m_verticalChannelAngle_TW360_96_sin_vA_RA[i] = sin(vA * m_calRA);
      }
    } else {
      for (int i = 0; i < m_channelNumber; i++) {
        double vA = m_verticalChannelAngle_TW360[i] + m_verticalOffset;
        m_verticalChannelAngle_TW360_cos_vA_RA[i] = cos(vA * m_calRA);

        m_verticalChannelAngle_TW360_sin_vA_RA[i] = sin(vA * m_calRA);
      }
    }
  }
  const int laserBlock = [this](uint8_t raw) {
    const uint8_t key = raw & 0x0F; // 保留低4位
    auto it = m_laserBlockMap.find(key);
    return (it != m_laserBlockMap.end()) ? it->second : 4; // 默认返回4
  }(udpData[98 + 267]);

  if (m_laserBlock != laserBlock) {
    m_laserBlock = laserBlock;
  }
  m_laser_blockSize = m_channelNumber / m_laserBlock;
  m_laserBlockOffset_1 =
    SignedTwoHextoInt(udpData[98 + 268], udpData[98 + 269]) * 0.01;
  m_laserBlockOffset_2 =
    SignedTwoHextoInt(udpData[98 + 270], udpData[98 + 271]) * 0.01;
  // PCF帧类型，用户双回波、用户单回波、标定协议
  PCF_type = (udpData[31] & 0xF0) >> 4;
  m_TW360Status = (udpData[33] & 0x01);
  // TW_INFO_TIME << "m_TW360Status:" << int(m_TW360Status) << std::endl;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame, sec, usec);

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_TW360S_24_serialport(const char *udpData, size_t packetLength,
                                                     unsigned int *sec,
                                                     unsigned int *usec) {
  // 检查包类型是否为DIF (14字节: 3为DIF数据)
  if ((unsigned char)udpData[14] != 0x03) {
    UnifiedLog("TW_ERR", "Package type wrong.");
    return;
  }

  DeviceInfoFrame deviceInfoFrame;

  DecodeDIFImp_serialport(udpData, deviceInfoFrame, packetLength);

  // 供 QueryDiagValue / QueryTempValue / QueryBoardVersion 等读取最新 DIF 缓存
  {
    std::lock_guard<std::mutex> lock(_mutex);
    _diag_lastFrame = deviceInfoFrame;
  }

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_TW360S_16_serialport(const char *udpData,
                                                     unsigned int *t_sec,
                                                     unsigned int *t_usec) {
  // 检查包类型是否为DIF (14字节: 3为DIF数据)
  if ((unsigned char)udpData[14] != 0x03) {
    UnifiedLog("TW_ERR", "Package type wrong.");
    return;
  }

  DeviceInfoFrame deviceInfoFrame;

  DecodeDIFImp_serialport(udpData, deviceInfoFrame, SERIAL_DIF_FRAME_SIZE);

  // privateData 已在 DecodeDIFImp_serialport 中按 106 字节写入，其余保持 0；
  // DeviceInfoFrame 赋值拷贝完整 1024 字节数组，可安全更新诊断缓存供 QueryTempValue 等使用
  {
    std::lock_guard<std::mutex> lock(_mutex);
    _diag_lastFrame = deviceInfoFrame;
  }

  _lidarObserver->OnDeviceInfoFrame(_lidarInfo, deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_Scope128S(const char *udpData, unsigned int *sec,
                                      unsigned int *usec) {
  _lidarTypeFromDIF = (unsigned int)(udpData[11]);
  // ABC
  int hex8_mirrorA = (unsigned char)udpData[508 + 4 * 14 + 1];
  int hex8_mirrorB = (unsigned char)udpData[508 + 4 * 14 + 2];
  int hex8_mirrorC = (unsigned char)udpData[508 + 4 * 14 + 3];

  // 提取该字节的高4位（第4位到第7位）,将结果右移4位便于读取,β角标志位
  int scp128SBetaAnglePS = (udpData[750] & 0xF0) >> 4;

  float mirrorA = (hex8_mirrorA - 128) * 0.01;
  float mirrorB = (hex8_mirrorB - 128) * 0.01;
  float mirrorC = (hex8_mirrorC - 128) * 0.01;

  if (!IsEqualityFloat3(mirrorA + m_MirrorVerAngleOffset[0],
                        m_skewing_scope128S_Angle[0])) {
    m_skewing_scope128S_Angle[0] = mirrorA + m_MirrorVerAngleOffset[0];
    m_skewing_sin_scope128S[0] = sin(m_skewing_scope128S_Angle[0] * m_calRA);
    m_skewing_cos_scope128S[0] = cos(m_skewing_scope128S_Angle[0] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorB + m_MirrorVerAngleOffset[1],
                        m_skewing_scope128S_Angle[1])) {
    m_skewing_scope128S_Angle[1] = mirrorB + m_MirrorVerAngleOffset[1];
    m_skewing_sin_scope128S[1] = sin(m_skewing_scope128S_Angle[1] * m_calRA);
    m_skewing_cos_scope128S[1] = cos(m_skewing_scope128S_Angle[1] * m_calRA);
  }

  if (!IsEqualityFloat3(mirrorC + m_MirrorVerAngleOffset[2],
                        m_skewing_scope128S_Angle[2])) {
    m_skewing_scope128S_Angle[2] = mirrorC + m_MirrorVerAngleOffset[2];
    m_skewing_sin_scope128S[2] = sin(m_skewing_scope128S_Angle[2] * m_calRA);
    m_skewing_cos_scope128S[2] = cos(m_skewing_scope128S_Angle[2] * m_calRA);
  }

  for (int i = 0; i < 4; i++) {
    m_Scope128SPosLaserOffset[3 - i] = udpData[508 + 0xE8 + i] / 6.0 - 3.0;
    m_Scope128SPosLaserOffset[4 + i] =
      m_Scope128SPosLaserOffset[3 - i]; // laser1与8共用同一个值,2&7; 3&6; 4&5
    m_Scope128SNegLaserOffset[3 - i] = udpData[508 + 0xEC + i] / 6.0 - 3.0;
    m_Scope128SNegLaserOffset[4 + i] =
      m_Scope128SNegLaserOffset[3 - i]; // laser1与8共用同一个值
  }

  double scope128SNegBetaAngleOffset =
    ((((unsigned char)udpData[508 + 0x7A] << 8) | (unsigned char)udpData[508 + 0x7B]) & 0x01ff) * 0.01 - 2.56;

  double scope128SPosBetaAngleOffset =
    (((((unsigned char)udpData[508 + 0x79] << 8) | (unsigned char)udpData[508 + 0x7A]) >> 1) & 0x01ff) * 0.01 - 2.56;

  if (scope128SNegBetaAngleOffset != m_Scope128SNegBetaAngleOffset) {
    for (int i = 0; i < 32; i++) {
      double vA_N =
        m_verticalChannelsAngle_SCP128N[i] + scope128SNegBetaAngleOffset;
      m_verticalChannelAngle_scp128SN_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scp128SN_cos_vA_RA[i] = cos(vA_N * m_calRA);
    }

    m_Scope128SNegBetaAngleOffset = scope128SNegBetaAngleOffset;
  }

  if (scope128SPosBetaAngleOffset != m_Scope128SPosBetaAngleOffset) {
    for (int i = 0; i < 32; i++) {
      double vA_N =
        m_verticalChannelsAngle_SCP128SP[i] + scope128SPosBetaAngleOffset;
      m_verticalChannelAngle_scp128SP_sin_vA_RA[i] = sin(vA_N * m_calRA);
      m_verticalChannelAngle_scp128SP_cos_vA_RA[i] = cos(vA_N * m_calRA);
    }

    m_Scope128SPosBetaAngleOffset = scope128SPosBetaAngleOffset;
  }

  m_negtive_back_startAngle =
    TwoHextoInt(udpData[508 + 0xB2], udpData[508 + 0xB3]) * 0.01 - 1.0; // 由于pl计算误差，左右各扩充1°
  m_negtive_back_endAngle =
    TwoHextoInt(udpData[508 + 0xB6], udpData[508 + 0xB7]) * 0.01 + 1.0;
  m_positive_back_startAngle =
    TwoHextoInt(udpData[508 + 0xBA], udpData[508 + 0xBB]) * 0.01 - 1.0;
  m_positive_back_endAngle =
    TwoHextoInt(udpData[508 + 0xBE], udpData[508 + 0xBF]) * 0.01 + 1.0;

  PCF_type = (udpData[31] & 0xF0) >> 4;

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame, sec, usec);

  PublishScopeDIF(deviceInfoFrame);
}

void LidarDevice::DecodeDIFData_ScopeX(const char *udpData, unsigned int *t_sec,
                                       unsigned int *t_usec) {
  _lidarTypeFromDIF = (unsigned int)(udpData[11]);

  // 提取该字节的高4位（第4位到第7位）,将结果右移4位便于读取,β角标志位
  PCF_type = (udpData[31] & 0xF0) >> 4;

  // 更新竖直角度补偿
  double verticalOffset = SignedTwoHextoInt(udpData[392 + 121], udpData[392 + 122]) * 0.01;
  if(m_verticalOffset != verticalOffset) {
    m_verticalOffset = verticalOffset;
    for (int i = 0; i < 96; i++) {
      double vA = m_verticalChannelAngle_ScopeX[i] + m_verticalOffset;
      m_verticalChannelAngle_ScopeX_sin_vA_RA[i] = sin(vA * m_calRA);
      m_verticalChannelAngle_ScopeX_cos_vA_RA[i] = cos(vA * m_calRA);
    }
  }

  DeviceInfoFrame deviceInfoFrame;
  DecodeDIFImp(udpData, deviceInfoFrame, t_sec, t_usec);
  
  // 解析外部参数
  ExtrinsicParams params;
  int startIndex = 392 + 18;
  params.x = SignedTwoHextoInt(udpData[startIndex + 0], udpData[startIndex + 1]) * 0.01;
  params.y = SignedTwoHextoInt(udpData[startIndex + 2], udpData[startIndex + 3]) * 0.01;
  params.z = SignedTwoHextoInt(udpData[startIndex + 4], udpData[startIndex + 5]) * 0.01;
  params.roll = TwoHextoInt(udpData[startIndex + 6], udpData[startIndex + 7]) * 0.1;
  params.pitch = TwoHextoInt(udpData[startIndex + 8], udpData[startIndex + 9]) * 0.1;
  params.yaw = TwoHextoInt(udpData[startIndex + 10], udpData[startIndex + 11]) * 0.1;
  if (m_transformMoveX != params.x || m_transformMoveY != params.y || m_transformMoveZ != params.z) {
    SetXYZTransVec(params.x, params.y, params.z);
  }
  if (m_transformRotateX != params.roll || m_transformRotateY != params.pitch || m_transformRotateZ != params.yaw) {
    // 设置旋转角度,旋转时应用z-y-x（yaw-pith-roll）
    SetXYZRotateAngle(params.roll, params.pitch, params.yaw);
  }
  PublishScopeDIF(deviceInfoFrame);
}


void LidarDevice::RotatePoint(TWPoint &point) {
  if (!m_rotate_enabled)
    return;

  double x_tmp1 = point.x;
  double y_tmp1 = point.y;
  double z_tmp1 = point.z;
  point.x = m_rotationMatrix[0][0] * x_tmp1 + m_rotationMatrix[0][1] * y_tmp1 + m_rotationMatrix[0][2] * z_tmp1;
  point.y = m_rotationMatrix[1][0] * x_tmp1 + m_rotationMatrix[1][1] * y_tmp1 + m_rotationMatrix[1][2] * z_tmp1;
  point.z = m_rotationMatrix[2][0] * x_tmp1 + m_rotationMatrix[2][1] * y_tmp1 + m_rotationMatrix[2][2] * z_tmp1;
}

void LidarDevice::TranslatePoint(TWPoint &point) {
  if (!m_move_enabled)
    return;

  point.x += m_transformMoveX;
  point.y += m_transformMoveY;
  point.z += m_transformMoveZ;
}

void LidarDevice::TransXForwardPoint(TWPoint &point) {
  if (!m_x_forward_flag)
    return;

  double x_tmp1 = point.x;
  double y_tmp1 = point.y;
  x_tmp1 = point.y;
  y_tmp1 = -point.x;
  point.x = x_tmp1;
  point.y = y_tmp1;
}

int LidarDevice::pulseToIntensity(double pulse) {
  int intensity = (pulse / ScopePulseMapValue * 255.0 + 0.5);
  return intensity > 255 ? 255 : intensity;
}

bool LidarDevice::IsEqualityFloat3(const double value1, const double value2) {
  return fabs(value1 - value2) < 0.001;
}

bool LidarDevice::IsEqualityFloat5(const double value1, const double value2) {
  return fabs(value1 - value2) < 0.00001;
}

int LidarDevice::GetDuettoBlockNumber(double angle, int mirror, int lORr) {
  if (angle < m_startAngle && 1 == mirror) {
    m_blockNumberForDuetto[0] = 1;    // RA 1-1000
    m_blockNumberForDuetto[1] = 2001; // RB
    m_blockNumberForDuetto[2] = 4001; // RC
    m_blockNumberForDuetto[3] = 3001; // LA
    m_blockNumberForDuetto[4] = 5001; // LB
    m_blockNumberForDuetto[5] = 1001; // LC
    return 0;
  } else {
    return m_blockNumberForDuetto[mirror + lORr * 3]++;
  }
}
void LidarDevice::ReportFrameExceptions() {
  // 1. 上报UDP包不连续异常
  if (!_udpDiscontinuousExceptions.empty()) {
    std::string combinedMsg;
    for (size_t i = 0; i < _udpDiscontinuousExceptions.size(); ++i) {
      combinedMsg += _udpDiscontinuousExceptions[i];
      if (i != _udpDiscontinuousExceptions.size() - 1) {
        combinedMsg += "\n";
      }
    }
    ReportException(Exception(TIPS_UDP_DISCONTINUOUS, combinedMsg));

    _udpDiscontinuousExceptions.clear(); // 清空容器，准备下一帧
  }

  // 2. 周期计数不连续
  if (_period_count_last_frame != -1 && _period_count_now_frame != 0 && _period_count_now_frame != _period_count_last_frame + 1 && !_isFirstFrame) {
    std::ostringstream oss;
    oss << "Detected period discontinuous, current period count: "
        << _period_count_now_frame
        << ", last period count: " << _period_count_last_frame;
    std::string info_msg = oss.str();
    ReportException(Exception(TIPS_FRAME_DISCONTINUOUS, info_msg));
    CheckAndSetExceptionFlag();
  }

  // 3. 整帧UDP包数量过少。第一帧由于后半帧才会收到DIF数据，所以不做判断
  bool isUdpCountUnderflow = (_udp_count < _packets_per_frame_in_theory - 100);
  if (_lidarType == LT_TW360) {
    // TW360按点云包长区分单双回波: 1348双回波, 1016单回波
    if (_curPacketLength == 1016) {
      isUdpCountUnderflow = (_udp_count <= 160);
    } else if (_curPacketLength == 1348) {
      isUdpCountUnderflow = (_udp_count <= 460);
    } else {
      isUdpCountUnderflow = (_udp_count <= 460);
    }
  }
  if (isUdpCountUnderflow && !_isFirstFrame) {
    // std::cout << "isUdpCountUnderflow:" << isUdpCountUnderflow << std::endl;
    int expected_count = _packets_per_frame_in_theory;
    int lost_count = expected_count - _udp_count;
    float loss_percentage = (lost_count * 100.0f) / expected_count;
    std::ostringstream oss;
    oss << "UDP packets received: " << _udp_count << ", lost: " << lost_count
        << " (" << loss_percentage
        << "% loss). Expected udp count per frame is " << expected_count;
    std::string info_msg = oss.str();
    ReportException(Exception(ERR_UDP_COUNT_UNDERFLOW, info_msg));
    CheckAndSetExceptionFlag();
  }

  // 4.如果使用系统时间，判断最后一个点的时间与当前时间差值是否过大，大于50ms报异常

#ifdef POINT_TYPE_CUSTOM
  if (!_is_lidar_time) {
    uint64_t nowTime = CalNowTime();
    int lastIndex = _pointCloudPtr->points.size() - 1;
    uint64_t pointCloudTime =
      static_cast<uint64_t>(_pointCloudPtr->points[lastIndex].t_sec) * 1000 + _pointCloudPtr->points[lastIndex].t_usec / 1000;
    unsigned int time_diff = pointCloudTime < nowTime ? nowTime - pointCloudTime : pointCloudTime - nowTime; // 单位ms
    if (time_diff > 50) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2);
      oss << "The time difference between the last point and the current "
             "system time is too large: "
          << time_diff << " ms."
          << "Now time:" << nowTime << " ms."
          << " Point cloud time:" << pointCloudTime << " ms.";
      std::string info_msg = oss.str();
      ReportException(Exception(ERR_TIME_DIFF_LARGE, info_msg));
      CheckAndSetExceptionFlag();
    }
  }
#endif
}
void LidarDevice::ReportDIFExceptions() {
  // RESET 后自检/低功耗启动阶段帧号归零、雷达时钟跳变，不算会话内丢包
  if (_diag_lastFrame.workMode != WORK_MODE) {
    return;
  }
  if (_nowDIF_count < _lastDIF_count) {
    return;
  }
  int timeDiff = static_cast<int>(
    static_cast<int64_t>(_nowDIFstamp) - static_cast<int64_t>(_lastDIFstamp));
  if (timeDiff < 0) {
    return;
  }
  // TW360 DIF 约 10Hz，阈值 200ms；S360 串口 DIF 约 1Hz，阈值 2000ms
  const int difIntervalLimitMs = UsesS360DeviceProfile(_lidarType) ? 2000 : 200;
  bool isDIFDiscontinuous =
    (_nowDIF_count != (_lastDIF_count + 1)) || (timeDiff > difIntervalLimitMs);
  // std::cout<<"_nowDIFstamp:"<<_nowDIFstamp<<",
  // _lastDIFstamp:"<<_lastDIFstamp<<", timeDiff:"<<timeDiff<<"ms"<<std::endl;

  // 判断DIF的有效性：帧号是否连续，时间差是否在型号对应间隔内
  if (_isLidarReady && isDIFDiscontinuous) {
    auto formatTime = [](uint64_t ms) {
      std::ostringstream oss;
      oss << ms / 1000 << "." << std::setw(6) << std::setfill('0')
          << (ms % 1000) * 1000 << "s";
      return oss.str();
    };
    std::ostringstream oss;
    oss << "Detected DIF discontinuous ("
        << (_is_lidar_time ? "Lidar" : "System") << " Time), "
        << "current DIF: " << _nowDIF_count << ", last DIF: " << _lastDIF_count;

    if (!_is_lidar_time) {
      oss << ", frame receive time: " << formatTime(_lastDIFstamp)
          << ", system time: "
          << formatTime(
               _nowDIFstamp); // 使用系统时间的话，判断收到的时间与系统时间差值
    } else {
      oss << ", current DIF Time:"
          << formatTime(_nowDIFstamp) // 使用雷达时间，判断两帧dif的时间差值
          << ", last DIF Time:" << formatTime(_lastDIFstamp);
    }

    oss << ", time diff: " << timeDiff << "ms";

    std::string info_msg = oss.str();
    ReportException(Exception(ERR_DIF_FRAME_DISCONTINUOUS, info_msg));
    _detectedException = true;
  }
}
void LidarDevice::HandleExceptionAndDiagnostic(uint32_t frameSecond) {
  // 有异常时，输出后续连续10帧的诊断信息
  if (_detectedException && _exceptionCount > 0) {
#ifdef __linux__
    SPDLOG_INFO("[Exception] Outputting diagnostic data ({} frames remaining)",
                _exceptionCount);
#endif
    QueryDiagnosticIfInitialized();
    _exceptionCount--;

    if (_exceptionCount == 0) {
#ifdef __linux__
      SPDLOG_INFO("[Exception] Completed 10-frame diagnostic logging");
#endif
      _detectedException = false;
      _exceptionCount = 10;
      _DIFstamp_sec = frameSecond;
    }
    return;
  }

  // 间隔1s报告诊断原始值
  int outputInterval = _lidarType == LT_TW360 ? 1 : 10;

  if (frameSecond - _DIFstamp_sec >= outputInterval && _isLidarReady) {
    if (frameSecond - _DIFstamp_sec == outputInterval) {
#ifdef __linux__
      SPDLOG_INFO("[Diagnostic] Querying raw diagnostic values (~{}s interval)", outputInterval);
#endif
    } else {
#ifdef __linux__
      SPDLOG_INFO("[Diagnostic] Querying raw diagnostic values ({}s interval)",
                  (frameSecond - _DIFstamp_sec));
#endif
      _detectedException = true;
    }

    QueryDiagnosticIfInitialized();
    _DIFstamp_sec = frameSecond;
  }
}

void LidarDevice::ProcessLidarSpecificLogic(const unsigned int &frameSecond) {
  switch (_lidarType) {
  case LT_TW360:
    ReportDIFExceptions(); // 判断dif的帧号是否连续，时间差是否异常
    HandleExceptionAndDiagnostic(frameSecond);
    break;
  case LT_TW360S_24_serialPort_B:
  case LT_TW360S_24_ETH:
  case LT_TW360S_16_serialPort_A2:
    ReportDIFExceptions(); // 判断dif的帧号是否连续，时间差是否异常
    HandleExceptionAndDiagnostic(frameSecond);
    break;
  case LT_Scope128:
  case LT_Scope128S: // SCP128/SCP128S 可共用入口；仅 PS 7.0.x→128S，其余→128
    if (_scopeAutoDetect) break; // 首帧 DIF 已在 DecodeImp 中确定型号，本次会话保持不变。
    _lidarType = (_diag_lastFrame.psVersion[0] == '7' &&
                  _diag_lastFrame.psVersion[2] == '0')
                   ? LT_Scope128S
                   : LT_Scope128;
    break;
  default:
    break;
  }
}

void LidarDevice::WritePacketToFile(
  const UDPPackage::Ptr packet) // 将udp包写入bin中
{
  // 写入udp包头的时间戳，frame id，同raw udp保存为msg的方式
  _recordFile.write(reinterpret_cast<const char *>(&packet->t_sec),
                    sizeof(packet->t_sec));
  _recordFile.write(reinterpret_cast<const char *>(&packet->t_usec),
                    sizeof(packet->t_usec));
  _recordFile.write(reinterpret_cast<const char *>(&packet->frameIndex),
                    sizeof(packet->frameIndex));

  _recordFile.write(reinterpret_cast<const char *>(&packet->m_length),
                    sizeof(packet->m_length));

  // 写入数据：
  _recordFile.write(packet->m_szData, packet->m_length);
}

bool LidarDevice::StartUdpRecording(const std::string &filename,
                                    int durationSeconds) {
  std::lock_guard<std::mutex> lock(_fileMutex);
  _recordFile.open(filename,
                   std::ios::binary | std::ios::out); // 清空文件，从头进行写入
  if (!_recordFile.is_open()) {
    UnifiedLog("TW_ERR", "Record failed, file can not open.");
    return false;
  }

  _recordFilePath = filename;

  // 丢弃上次录制未写完的残留包，避免写入本次新文件
  _recordQueue.Clear();

  const uint64_t session = _recordSession.fetch_add(1) + 1;

  // 启动写文件的线程
  _recordThread = std::thread(std::bind(&LidarDevice::RecordThread, this));
  _recordRunning = true;
  _enableUdpRecording = true;
  UnifiedLog("TW_INFO",
             "RecordThread start now, bin file path: " + std::string(filename));
  if (durationSeconds > 0) {
    std::thread([this, durationSeconds, session]() {
      std::this_thread::sleep_for(std::chrono::seconds(durationSeconds));
      if (_recordSession.load() == session) {
        StopUdpRecording();
      }
    }).detach();
  }
  return true;
}

void LidarDevice::StopUdpRecording() {
  _recordSession.fetch_add(1);
  // 重置标志位
  _enableUdpRecording = false;

  // 等待线程结束
  if (_recordRunning) {
    _recordRunning = false;
    if (_recordThread.joinable())
      _recordThread.join();
    UnifiedLog("TW_INFO", std::string("Stopping udp recording..."));
  }

  // 关闭文件
  std::lock_guard<std::mutex> lock(_fileMutex);
  if (_recordFile.is_open()) {
    _recordFile.close();
    UnifiedLog("TW_INFO", std::string("File closed successfully."));
  }
}

bool LidarDevice::StartFrameCsvLog(const std::string &filename) {
  StopFrameCsvLog();
  if (filename.empty() ) {
    UnifiedLog("TW_ERR", "StartFrameCsvLog failed, filename is empty.");
    return false;
  }

  bool write_header = true;
  {
    std::ifstream existing(filename);
    if (existing.good() &&
        existing.peek() != std::char_traits<char>::eof()) {
      write_header = false;
    }
  }

  std::lock_guard<std::mutex> lock(_frameCsvMutex);
  _frameCsv.open(filename, std::ios::out | std::ios::app);
  if (!_frameCsv.is_open()) {
    UnifiedLog("TW_ERR", "StartFrameCsvLog failed, file can not open: " +
                           filename);
    return false;
  }
  if (write_header) {
    _frameCsv << "frame_id,timestamp_sec,timestamp_usec,packet_count,valid_points\n";
    _frameCsv.flush();
  }
  _frameCsvEnabled.store(true, std::memory_order_release);
  UnifiedLog("TW_INFO", "Frame CSV log start, path: " + filename);
  return true;
}

void LidarDevice::StopFrameCsvLog() {
  _frameCsvEnabled.store(false, std::memory_order_release);
  std::lock_guard<std::mutex> lock(_frameCsvMutex);
  if (_frameCsv.is_open()) {
    _frameCsv.flush();
    _frameCsv.close();
    UnifiedLog("TW_INFO", "Frame CSV log stopped.");
  }
}

void LidarDevice::AppendFrameCsvIfEnabled() {
  if (!_frameCsvEnabled.load(std::memory_order_relaxed))
    return;
  if (!_pointCloudPtr)
    return;

  const uint64_t ts =
    (_stampType == "first_point") ? _first_stamp : _stamp;
  std::lock_guard<std::mutex> lock(_frameCsvMutex);
  if (!_frameCsv.is_open())
    return;
  _frameCsv << _period_count_now_frame << ',' << (ts / 1000000) << ','
            << (ts % 1000000) << ',' << _udp_count << ','
            << _pointCloudPtr->size() << '\n';
}
// 预判断分帧点，上位机解析pcap包用。开放总包数、包计数、周期计数字段
bool LidarDevice::CalculateFrameBoundaryEx(
  const char *udpData,
  void *maxAngle,   // 对应 PRE_LOAD_PCAP_FILE_CALCULATE_EX 里的判断
  int totalPackets, // 每帧理论包数

  int p1, int p2, // 周期计数下标
  int c1, int c2  // 当前包计数下标
) {
  int cur_pkg = TwoHextoInt(udpData[c1], udpData[c2]); // 当前包计数
  int per_val = TwoHextoInt(udpData[p1], udpData[p2]); // 当前周期计数

  _period_count_now_frame = _period_count;
  _packets_per_frame_in_theory = totalPackets;

  // 逻辑 A: 达到最大包数
  if (cur_pkg == totalPackets) {
    _cur_udp_count = cur_pkg;
    _has_max_count = true;
    return true;
  }

  // 逻辑 B: 周期切换且包数回落
  if (_period_count != per_val && _cur_udp_count > cur_pkg) {
    _cur_udp_count = cur_pkg;
    _period_count = per_val;
    if (!_has_max_count) {
      return true;
    }
    _has_max_count = false;
  }

  // 更新状态
  _cur_udp_count = cur_pkg;
  _period_count = per_val;

  return false;
}
void LidarDevice::PrintDIFDeviceInfo(const DeviceInfoFrame &deviceInfoFrame,
                                     const unsigned char *udpData) {
  // --- 1. 解析设备型号相关临时变量 (Byte 18-20) ---
  char stageVal = udpData[18];
  int batch = udpData[19];
  int modelId = udpData[20];
  const char *stageStr = "Unknown";
  if (stageVal == 0x11)
    stageStr = "B1";
  else if (stageVal == 0x21)
    stageStr = "C1";
  else if (stageVal == 0x31)
    stageStr = "D1";

  // --- 2. 解析硬件版本相关临时变量 (Byte 31-32) ---
  // 使用你提供的 TwoHextoInt 解析大端序 uint16
  uint16_t hwRaw = (uint16_t)TwoHextoInt(udpData[31], udpData[32]);
  int hw_transceiver = (hwRaw >> 8) & 0x0F; // b[11,8]收发板
  int hw_mainboard = (hwRaw >> 4) & 0x0F;   // b[7,4]主板
  int hw_databoard = (hwRaw & 0x0F);        // b[3,0]数据板

  std::stringstream ss;
  ss << "\n[Lidar Device Info (Serial)]";
  // 打印设备型号详情
  ss << "\n  - Device Model    : ID:" << modelId << ", Stage:" << stageStr
     << ", Batch:" << batch;

  // 打印硬件版本详情 (T:收发板, M:主板, D:数据板)
  ss << "\n  - Hardware Ver    : T:" << hw_transceiver << ", M:" << hw_mainboard
     << ", D:" << hw_databoard;

  ss << "\n  - Protocol Version: v" << (int)(udpData[2]) << "."
     << (int)(udpData[3]) << "\n  - DIF Frame Count: " << _nowDIF_count
     << "\n  - Device Type: " << (int)deviceInfoFrame.deviceType
     << " (S360 ID:11)"
     << "\n  - Device SN: " << deviceInfoFrame.deviceNumber
     << "\n  - PS(Mainboard) Ver: " << deviceInfoFrame.psVersion
     << "\n  - PL(DataBoard) Ver: " << deviceInfoFrame.plVersion
     << "\n  - Work Mode: " << (int)deviceInfoFrame.workMode;

  // 辅助解析：将工作模式转换为易读文字
  switch (deviceInfoFrame.workMode) {
  case 0x00:
    ss << " (Normal)";
    break;
  case 0x02:
    ss << " (Fault)";
    break;
  case 0x03:
    ss << " (LowEnergy)";
    break;
  case 0x04:
    ss << " (Standby)";
    break;
  case 0x05:
    ss << " (OTA)";
    break;
  default:
    ss << " (Other)";
    break;
  }

  ss << "\n  - Work Status: " << (int)deviceInfoFrame.workStatus;

  // 辅助解析：将运行状态转换为易读文字
  switch (deviceInfoFrame.workStatus) {
  case 0x00:
    ss << " (OK)";
    break;
  case 0x01:
    ss << " (Warning)";
    break;
  case 0x02:
    ss << " (Error)";
    break;
  case 0x03:
    ss << " (Critical)";
    break;
  }

  // 提取解析出的硬件时间戳进行打印
  unsigned int frameSecond =
    FourHexToInt((unsigned char)udpData[6], (unsigned char)udpData[7],
                 (unsigned char)udpData[8], (unsigned char)udpData[9]);
  unsigned int frameMicrosecond =
    FourHexToInt((unsigned char)udpData[10], (unsigned char)udpData[11],
                 (unsigned char)udpData[12], (unsigned char)udpData[13]);

  char timeStr[64];
  snprintf(timeStr, sizeof(timeStr), "%u.%06u", frameSecond, frameMicrosecond);
  ss << "\n  - Lidar Hardware Time: " << timeStr;

  // 最终通过 UnifiedLog 打印
  UnifiedLog("TW_INFO", ss.str());
}

} // namespace tanway
