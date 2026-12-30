#pragma once

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace tanway {

constexpr int kUdpMaxLength = 1600;

// ---------------------------------------------------------------------------
// 型号 / 回波 / 工作模式
// ---------------------------------------------------------------------------
enum LidarType {
  LT_Unknow = -1,
  LT_Tensor16 = 0,
  LT_Tensor32 = 1,
  LT_Scope192 = 2,
  LT_Duetto = 3,
  LT_TempoA1 = 4,
  LT_TempoA2 = 5,
  LT_ScopeMini = 6,
  LT_TempoA3 = 7,
  LT_TempoA4 = 8,
  LT_Tensor48 = 9,
  LT_Tensor48_Depth = 10,
  LT_Scope256 = 11,
  LT_Scope256_Depth = 12,
  LT_FocusB1 = 13,
  LT_Scope256_SmallBlind = 14,
  LT_FocusB2_B3_MP = 15,
  LT_Scope128H = 16,
  LT_Scope128 = 17,
  LT_Scope128F = 18,
  LT_FocusB2_64 = 19,
  LT_FocusT = 20,
  LT_TW360 = 21,
  LT_Scope128S = 22,
  LT_C2503 = 23,
  LT_Scope_G = 25,
  LT_ScopeX = 27,
  LT_TW360S_16_serialPort_A2 = 30,
  LT_TW360S_24_serialPort_B = 31,
  LT_TW360S_24_ETH = 32,
  LT_Total
};

inline bool IsSerialLidarType(LidarType type) {
  return type == LT_TW360S_16_serialPort_A2 || type == LT_TW360S_24_serialPort_B;
}

// S24 control protocol is shared by serial and Ethernet transports.
inline bool UsesS360ControlProtocol(LidarType type) {
  return IsSerialLidarType(type) || type == LT_TW360S_24_ETH;
}

inline bool IsS24BProtocol(LidarType type) {
  return type == LT_TW360S_24_serialPort_B || type == LT_TW360S_24_ETH;
}

inline bool UsesS360DeviceProfile(LidarType type) {
  return IsSerialLidarType(type) || IsS24BProtocol(type);
}

// ScopeX2 控制命令与 TW360 相同（0xA0/0xA1/0xA4）。不含整包 StartUpdateLidar。
inline bool UsesTw360ControlProtocol(LidarType type) {
  return type == LT_TW360 || type == LT_ScopeX;
}

enum EchoNum { EchoNone = 0,
               Echo1 = 0x01,
               Echo2 = 0x02,
               Echo3 = 0x04 };

enum LidarMode {
  WORK_MODE = 0x00,
  LOWENERGY_MODE = 0x03,
  STANDBY_MODE = 0x04,
  OTA_MODE = 0x05,
  SELFCHECK_MODE = 0x08,
  RESET
};

enum AlgoID {
  UNKNOW = 0,
  UNDISTORT_POINT = 1,
  SUNLIGHT_NOISE = 2,
  SUNLIGHT_NOISE_V2 = 3,
  RAIN_POINT = 4,
  UNDER_GROUND_POINT = 5,
  MIRROR_MOTION_COMPENSATION = 6,
  OUTLIER_POINT = 7,
  CROSSTALK = 8,
  DISTURB_POINT = 9,
  JOINT_ABC = 10,
  REFLECT_CALIB = 11,
  DRAG_POINT = 12,
  RAINFOG_FILTER = 13,
  HIGHREF_FILTER = 14,
  SUNLIGHT_NOISE_V3 = 15,
  DELETE_POINT = 16,
  CROSSTALK2 = 17,
  SMALLBLIND = 18,
  DISCRETE_POINT = 19,
  CloseRange_Noise = 20,
  Motion_Point = 21,
  Two_Pass_Connection = 22,
  CloseRange_Noise_128 = 23,
  HighRef_128 = 24,
  FixedNoise_128 = 25,
  LidarInterfere_128 = 26,
  UNDISTORT_POINT2 = 27,
  SMALLBLIND_SCOPE128 = 28,
  HIGHREF_FILTER_128 = 29,
  HIGHREF_FILTER_TSP48 = 30,
  ROTATE_ALL_POINTCLOUD = 31,
  FILTER_POINTS_OF_INTEREST = 32,
  HIGHREF_FILTER_FOCT = 33,
  UNDISTORT_POINT_MOVE = 34,
  GROUND_DET = 35,
  INT_DIST_FILTER = 36,
  InterfereNoise_FILTER_360 = 37,
  GRASS_FILTER = 38
};

// ---------------------------------------------------------------------------
// 异常
// ---------------------------------------------------------------------------
enum ErrorCode {
  ERR_NONE = 0x00,
  ERR_INIT_SOCKET = 0x01,
  ERR_CREATE_SOCKET_POINT = 0x02,
  ERR_CREATE_SOCKET_GPS = 0x03,
  ERR_BIND_POINT = 0x04,
  ERR_BIND_GPS = 0x05,
  ERR_SETOPT_TIMEOUT_POINT = 0x06,
  ERR_SETOPT_TIMEOUT_GPS = 0x07,
  ERR_SOCKET_RECV_POINT = 0x08,
  ERR_SOCKET_RECV_GPS = 0x09,
  ERR_CREATE_SOCKET_DIF = 0x10,
  ERR_BIND_DIF = 0x11,
  ERR_SETOPT_TIMEOUT_DIF = 0x12,
  ERR_SOCKET_RECV_DIF = 0x13,
  ERR_SELECT_SOCKET = 0x14,
  ERR_OPEN_PCAP_FAILED = 0x51,
  ERR_PCAP_FILE_INVALID = 0x52,
  ERR_TIME_WINDOW = 0x61,
  ERR_UDP_COUNT = 0x62,
  ERR_UDP_COUNT_OVERFLOW = 0x63,
  ERR_UDP_COUNT_UNDERFLOW = 0x64,
  ERR_TIME_DIFF_LARGE = 0x65,
  ERR_DIF_FRAME_DISCONTINUOUS = 0x66,
  ERR_SOCKET_RECV_IMU = 0x70
};

enum TipsCode {
  TIPS_NONE = 0x00,
  TIPS_TIMEOUT_POINT = 0x01,
  TIPS_TIMEOUT_GPS = 0x02,
  TIPS_EXIT_POINT = 0x03,
  TIPS_EXIT_GPS = 0x04,
  TIPS_EXIT_DECODE = 0x05,
  TIPS_TIMEOUT_DIF = 0x06,
  TIPS_EXIT_DIF = 0x07,
  TIPS_TIMEOUT_SELECT = 0x08,
  TIPS_OPEN_PCAP_SUCCESS = 0x51,
  TIPS_PCAP_EXIT = 0x52,
  TIPS_REPEAT_PLAY = 0x53,
  TIPS_NOMATCH_DEVICE = 0x54,
  TIPS_INVALID_DEVICE = 0x55,
  TIPS_PCF_PACKET_LOSS = 0x80,
  TIPS_INVALID_POINTCLOUD = 0x81,
  TIPS_MISSING_DIF_DATA = 0x82,
  TIPS_DIF_INIT = 0x83,
  TIPS_UDP_DISCONTINUOUS = 0x84,
  TIPS_FRAME_DISCONTINUOUS = 0x85,
  TIPS_FRAME_COUNT_UDP = 0x86,
  TIPS_FRAME_COUNT_DIF = 0x87,
  TIPS_SERIAL_POOL_FALLBACK = 0x88,
  TIPS_SERIAL_POOL_BLOCKED = 0x89,
  TIPS_SERIAL_CRC_FAIL = 0x8A,
  TIPS_SERIAL_SYNC_LOSS = 0x8B,
  TIPS_SERIAL_BUFFER_OVERFLOW = 0x8C,
  TIPS_SERIAL_SORT_GAP = 0x8D
};

class Exception {
public:
  Exception() :
    m_exceptionErrorCode(ERR_NONE), m_exceptionTipsCode(TIPS_NONE) {
  }
  Exception(ErrorCode code, std::string msg) :
    m_exceptionErrorCode(code), m_exceptionTipsCode(TIPS_NONE),
    m_msg(std::move(msg)) {
  }
  Exception(TipsCode code, std::string msg) :
    m_exceptionErrorCode(ERR_NONE), m_exceptionTipsCode(code),
    m_msg(std::move(msg)) {
  }

  std::string ToString() const {
    return m_msg;
  }
  ErrorCode GetErrorCode() const {
    return m_exceptionErrorCode;
  }
  TipsCode GetTipsCode() const {
    return m_exceptionTipsCode;
  }

private:
  ErrorCode m_exceptionErrorCode;
  TipsCode m_exceptionTipsCode;
  std::string m_msg;
};

// ---------------------------------------------------------------------------
// OTA
// ---------------------------------------------------------------------------
enum FirmwareUpdateStatus {
  UPDATE_SUCCESS = 0,
  UPDATE_IN_PROGRESS = 1,
  ERR_FILE_NO_FOUND = -1,
  ERR_VALIDATION_FAILED = -2,
  ERR_OPEN_FAILED = -3,
  ERR_SET_OTA_MODE_FAILED = -4,
  ERR_START_TRANSMISSION = -5,
  ERR_SENDING_DATA = -6,
  ERR_WAIT_ACK_TIMEOUT = -7,
  ERR_DEVICE_RESPONSE = -8,
  ERR_SENDING_DATA_MAINBOARD = -9,
  ERR_SENDING_DATA_DATABOARD = -10
};

struct UpgradeOptions {
  uint32_t main_hardware_version = 0;
  uint32_t data_hardware_version = 0;
  uint32_t packet_size = 256;
  int start_ack_timeout_ms = 5000;
  int packet_ack_timeout_ms = 1000;
  int max_retries_start = 20;
  int max_retries_packet = 10;
  int ota_ack_timeout_ms = 3000;  // 数据帧等待 ACK 超时(毫秒)
  int max_retries_ota = 3;
  int ota_eb_timeout_ms = 10000;  // 保留字段，EB 已按超时重发处理
  int ota_retry_sleep_ms = 500;   // 超时/EB/E3 等重发前等待(毫秒)
  bool set_ota_mode_before_mainboard = true;
};

// ---------------------------------------------------------------------------
// 雷达配置参数
// ---------------------------------------------------------------------------
struct ExtrinsicParams {
  double x = 0;
  double y = 0;
  double z = 0;
  double roll = 0;
  double pitch = 0;
  double yaw = 0;
  ExtrinsicParams(double x = 0, double y = 0, double z = 0, double roll = 0,
                  double pitch = 0, double yaw = 0) :
    x(x), y(y), z(z), roll(roll), pitch(pitch), yaw(yaw) {
  }
};

struct NetworkConfig {
  std::string send_ip = "192.168.111.51";
  std::string gateway = "192.168.111.1";
  std::string subnet_mask = "255.255.255.0";
  std::string local_ip = "192.168.111.204";
  uint16_t pcf_port = 5600;
  uint16_t dif_port = 5700;
  uint16_t imu_port = 5900;
  uint8_t protocol_type = 1;
};

struct RegisterParam {
  uint16_t address = 0;
  uint32_t value = 0;
  uint8_t value_size = 0;
  RegisterParam(uint16_t address = 0, uint32_t value = 0,
                uint8_t value_size = 0) :
    address(address), value(value), value_size(value_size) {
  }
};

// ---------------------------------------------------------------------------
// 点云
// ---------------------------------------------------------------------------
struct Header {
  uint32_t seq = 0;
  uint64_t stamp = 0;
  std::string frame_id = "TanwayTP";
};

template <typename PointT>
#ifdef _MSC_VER
struct __declspec(align(16)) PointCloud
#elif defined(__GNUC__)
struct __attribute__((aligned(16))) PointCloud
#else
struct PointCloud
#endif
{
  typedef std::vector<PointT> Points;
  typedef std::shared_ptr<PointCloud<PointT>> Ptr;

  void push_back(PointT point) {
    points.push_back(point);
  }
  int size() const {
    return static_cast<int>(points.size());
  }
  void clear() {
    points.clear();
  }
  void reserve(unsigned int count) {
    points.reserve(count);
  }

  uint32_t height = 0;
  uint32_t width = 0;
  Header header;
  Points points;
};

// 回调点类型（非 PCL）
struct UserPoint {
  double x = 0;
  double y = 0;
  double z = 0;
  double intensity = 0;
  double distance = 0;
  int channel = 0;
  double angle = 0;
  double pulse = 0;
  int echo = 1;
  int mirror = 0;
  int left_right = 0;
  int block = 0;
  unsigned int t_sec = 0;
  unsigned int t_usec = 0;
  float time = 0;
  uint8_t confidence = 0;
  double apd_temp = 0;
  int pulseCodeInterval = 0;
};

typedef PointCloud<UserPoint> UserPointCloud;

#ifndef make_shared_point_cloud
#define make_shared_point_cloud std::make_shared<UserPointCloud>()
#endif

// 算法插件使用的内部点类型
struct TWPoint {
  double x = 0;
  double y = 0;
  double z = 0;
  double intensity = 0;
  double distance = 0;
  int channel = 0;
  double angle = 0;
  double pulse = 0;
  int echo = 1;
  int mirror = 0;
  int left_right = 0;
  int confidence = 0;
  int block = 0;
  unsigned int t_sec = 0;
  unsigned int t_usec = 0;
  float time = 0;
  double speed = 0;
  double encoding_interval = 0;
  double state = 0;
  double label = 0;
  bool framesplit = false;
  bool back_point = false;
  double apd_temp = 0;
  int pulseCodeInterval = 0;
  int cycle_count = 0;
  double distance_up_edge = 0;
  double distance_down_edge = 0;
  double peak = 0;
  float distance_raw = 0;
  float angle_raw = 0;
};

typedef PointCloud<TWPoint> TWPointCloud;

// ---------------------------------------------------------------------------
// 设备信息 / IMU / 原始包
// ---------------------------------------------------------------------------
struct LidarInfo {
  int lidarID = 0;
  std::string lidarIPOrPcapPath;
  std::string hostIPOrLidarIPForFilter;
  int pointcloudPort = 0;
  int DIFPort = 0;
  int IMUPort = 0;
  LidarType lidarType = LT_Unknow;
  bool online = true;
  uint64_t status = 0;
};

struct IMUData {
  IMUData() {
    std::memset(angular_velocity, 0, sizeof(angular_velocity));
    std::memset(linear_acceleration, 0, sizeof(linear_acceleration));
  }
  uint64_t stamp = 0;
  std::string frame_id = "TanwayTP";
  bool calibrate = false;
  float temperature = 0;
  float angular_velocity[3];
  float linear_acceleration[3];
  float gyro_noise = 0;
  float gyro_bias = 0;
  float accel_noise = 0;
  float accel_bias = 0;
};

struct DeviceInfoFrame {
  uint32_t header = 0;
  uint32_t deviceType = 0;
  uint32_t deviceNumber = 0;
  std::string psVersion;
  std::string plVersion;
  std::string main_internal_version;
  std::string data_internal_version;
  uint8_t workMode = 8;
  uint8_t workStatus = 0;
  uint8_t protocalType = 0;
  std::string SNCode;
  std::string local_addr;
  std::string send_addr;
  std::string local_gateway;
  std::string local_subnet_mask;
  uint16_t send_port_DIF = 0;
  uint16_t send_port_PCF = 0;
  uint16_t send_port_IMU = 0;
  uint32_t main_hardware_version = 0;
  uint32_t data_hardware_version = 0;
  uint32_t transceiver_hardware_version = 0;
  uint32_t main_internal_number = 0;
  uint32_t data_internal_number = 0;
  std::string rosSDKVersion;
  uint8_t privateData[1024] = {0};
  uint8_t diagStatus[64] = {0};
  double diagValue[64] = {0};
  uint16_t opticalPlateBlocked = 0;
};

struct UDPPackage {
  typedef std::shared_ptr<UDPPackage> Ptr;
  char m_szData[kUdpMaxLength]{};
  int m_length = 0;
  bool framed = false;
  uint64_t frameIndex = 0;
  unsigned int t_sec = 0;
  unsigned int t_usec = 0;
};

} // namespace tanway
