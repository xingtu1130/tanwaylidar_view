#pragma once

// Customer-facing API only. Implementation still compiles against include/.
// Virtual order must match include/ILidarDevice.h so tanway_lidar vtable lines up.
#include "LidarTypes.h"

#include <cfloat>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef TANWAY_API_EXPORT
#ifdef TANWAY_LIBRARY
#define TANWAY_API_EXPORT __declspec(dllimport)
#else
#define TANWAY_API_EXPORT __declspec(dllexport)
#endif
#endif
#else
#ifndef TANWAY_API_EXPORT
#if defined(__has_attribute)
#if __has_attribute(visibility)
#define TANWAY_API_EXPORT __attribute__((visibility("default")))
#endif
#endif
#ifndef TANWAY_API_EXPORT
#define TANWAY_API_EXPORT
#endif
#endif
#endif

namespace tanway {

class ILidarAlgo;

namespace TestLog {
constexpr uint32_t None = 0;
constexpr uint32_t XyzAll = 1u << 0;
constexpr uint32_t DecodeTime = 1u << 1;
}

/**
 * @brief 雷达数据与状态回调接口。由用户实现并在 ILidarDevice::Create 时传入。
 * @note 回调可能来自 SDK 内部工作线程，不要在回调里做耗时操作或再次调用会阻塞收包的接口。
 */
class TANWAY_API_EXPORT ILidarObserver {
public:
  /**
   * @brief 一帧点云就绪时回调。
   * @param lidarInfo 设备标识（ID、IP/端口、型号等）。
   * @param pointCloud 当前帧点云；点字段由 user_define.h / POINT_TYPE 决定。
   */
  virtual void OnPointCloud(const LidarInfo &lidarInfo,
                            const UserPointCloud &pointCloud) = 0;

  /**
   * @brief IMU 数据回调。时间戳来自 IMU 包内雷达时间，不受 SetLidarTime 影响。
   * @param lidarInfo 设备标识。
   * @param imu 角速度、线加速度等；单位受 SetGToMs2 影响。
   */
  virtual void OnIMU(const LidarInfo &lidarInfo, const IMUData &imu) = 0;

  /**
   * @brief 运行异常 / 提示回调（丢包、时间跳变、串口失败等）。
   * @param lidarInfo 设备标识。
   * @param e 错误码与文字说明，见状态码文档。
   */
  virtual void OnException(const LidarInfo &lidarInfo, const Exception &e) = 0;

  /**
   * @brief DIF（Device Information Frame）回调，含版本、工作模式、诊断等。
   * @param lidarInfo 设备标识。
   * @param deviceInfoFrame 最近一帧设备信息。
   */
  virtual void OnDeviceInfoFrame(const LidarInfo &lidarInfo,
                                 const DeviceInfoFrame &deviceInfoFrame) = 0;

  /**
   * @brief 离线预解析 PCAP 进度。process==100 表示解析完成。
   * @param lidarInfo 设备标识。
   * @param process 进度 0–100。
   * @param frame 当前已解析帧号。
   * @param stamp 当前帧时间戳。
   */
  virtual void OnParsePcapProcess(const LidarInfo &lidarInfo, int process,
                                  uint64_t frame, uint64_t stamp) = 0;

#ifdef __linux__
  /**
   * @brief 原始 UDP/串口数据包回调（Linux）。需先 SetUdpROSmsg(true)。
   * @param udp 原始包，含收包时刻 t_sec/t_usec 与 payload。
   */
  virtual void OnRawPacket(const UDPPackage::Ptr &udp) = 0;
#endif
#ifdef _WIN32
  /**
   * @brief Windows 诊断日志回调。实现侧会把 DIF 诊断文本送到这里。
   */
  virtual void OnDiagLog(const std::string &msg) = 0;
#endif
  /**
   * @brief 串口雷达线束类型被 DIF 锁定或切换后回调（每种线束触发一次）。
   * @param lidarInfo 设备标识。
   * @param label 线束可读名称。默认空实现，可不重写。
   */
  virtual void OnSerialRingTypeApplied(const LidarInfo &lidarInfo,
                                       const std::string &label) {
  }

protected:
  virtual ~ILidarObserver() {
  }
};

/**
 * @brief 点云后处理算法接口（去畸变、噪声、串扰等）。
 * @note 需先 SetConfigDirectory 指向含 algo_table.json 的目录，再 Create。
 *       创建后通过 ILidarDevice::SetLidarAlgo 挂到设备上。
 */
class TANWAY_API_EXPORT ILidarAlgo {
public:
  /**
   * @brief 按雷达型号创建算法实例。
   * @param lidarType 雷达型号。
   * @param jsonConfigFile 可选算法配置 JSON；空则使用 config 目录下默认表。
   */
  static std::unique_ptr<ILidarAlgo>
  Create(LidarType lidarType, const std::string &jsonConfigFile = "");

  /** @brief 算法库版本号。 */
  static std::string VersionNumber();

  /** @brief 算法库调试信息字符串。 */
  static std::string DebugString();

  /**
   * @brief 对一帧点云就地做算法处理。由 SDK 在点云回调前调用。
   * @param points 输入/输出点列表。
   */
  virtual void Process(TWPointCloud::Points &points) = 0;

  /**
   * @brief 运行时更新算法参数。
   * @param paramJson JSON 字符串。
   * @return 解析并应用成功为 true。
   */
  virtual bool UpdateAlgoParam(const std::string &paramJson) = 0;

  /** @brief 清空算法内部缓存（换包、Seek、重启解算前建议调用）。 */
  virtual void ClearCache() = 0;

  /**
   * @brief 当前已启用算法列表。
   * @return (AlgoID, 名称) 列表。
   */
  virtual std::vector<std::pair<int, std::string>>
  GetCurrentAlgorithms() const = 0;
};

/**
 * @brief 探维雷达设备主接口：收包、解算、查询与控制（模式/外参/OTA 等）。
 *
 * 典型顺序：
 * 1. SetConfigDirectory / InitLog（可选，Create 之前）
 * 2. Create
 * 3. 串口型号：SetSerialDualPortFlag + SetSerialDataPort / SetSerialMixedPortConfig
 * 4. SetLidarTime、SetEchoNum、SetLidarAlgo 等（Start 前）
 * 5. Start
 * 6. 控制面接口（SetLidarMode / OTA 等）在设备已连接后调用
 */
class TANWAY_API_EXPORT ILidarDevice {
public:
  /**
   * @brief 创建雷达设备实例。
   * @param lidarIPOrPcapPath 在线：雷达 IP；离线：PCAP 路径。串口模式可为占位 IP，不参与通信。
   * @param hostIPOrLidarIPForFilter 在线：主机 IP；离线：用于过滤的雷达 IP。
   * @param pointcloudPort 点云端口，默认 5600。串口模式占位即可。
   * @param DIFPort DIF 端口，默认 5700。
   * @param lidarObserver 回调对象，生命周期须长于本设备。
   * @param lidarType 雷达型号（LidarType）。
   * @param repeat 离线是否循环播放 PCAP；在线无效。
   * @param lidarID 多雷达时的设备 ID，默认 0。
   * @param IMUPort IMU 端口，默认 5900。
   */
  static std::unique_ptr<ILidarDevice>
  Create(const std::string &lidarIPOrPcapPath,
         const std::string &hostIPOrLidarIPForFilter, int pointcloudPort,
         int DIFPort, ILidarObserver *lidarObserver, LidarType lidarType,
         bool repeat = false, int lidarID = 0, int IMUPort = 5900);

  virtual ~ILidarDevice() {
  }

  /** @brief SDK 版本号。 */
  static std::string VersionNumber();

  /** @brief SDK 调试信息字符串。 */
  static std::string DebugString();

  /**
   * @brief 写入 ROS SDK 版本字符串，会出现在 DIF/诊断输出中。
   */
  virtual void SetRosSDKVersion(std::string rosSDKVersion) = 0;

  /**
   * @brief 设置配置目录（必须包含 algo_table.json）。
   * @note 须在 Create / ILidarAlgo::Create 之前调用。目录不存在、缺文件或 JSON 非法返回 false，不会回退到 cwd。
   */
  static bool SetConfigDirectory(const std::string &dir);

  /** @brief 当前配置目录路径。 */
  static std::string GetConfigDirectory();

  /**
   * @brief 初始化滚动文件日志。
   * @param log_level 级别，如 "info" / "debug" / "error"。
   * @param log_file 日志文件名。
   * @param log_size 单页日志大小（字节），对应 launch 中的 LogSize。
   * @param log_number 日志轮转页数（保留的备份文件数），对应 launch 中的 LogNumber。
   */
  static void InitLog(const std::string &log_level, const std::string &log_file,
                      int log_size, int log_number);

  /**
   * @brief 向 SDK 日志文件写一行（与 InitLog 同一套 spdlog / tw_log.log）。
   * @note 须先 InitLog，否则直接返回。不依赖 Create()，应用侧不要自己 #include spdlog。
   * @param message 日志正文。
   * @param log_level 级别：trace / debug / info / warn / error / fatal，默认 info。
   */
  static void WriteLog(const std::string &message,
                       const std::string &log_level = "info");

  /**
   * @brief 打开定制 dump 频道（覆盖写入）。默认 0（全关）。
   * @note 用 | 组合：SetTestLog(TestLog::XyzAll | TestLog::DecodeTime)。
   *       仍须先 InitLog，且日志级别需能写出对应内容（如 TRACE）。
   */
  static void SetTestLog(uint32_t logs);
  static uint32_t GetTestLog();

  /**
   * @brief 运行时调整日志级别（如 "info" / "debug" / "warn" / "error"）。
   */
  virtual void SetLogLevel(const std::string &log_level) = 0;

  /**
   * @brief 启动收包与解算。串口型号会打开数据口/控制口。
   * @param play 离线：false 只启动不回调点云；在线通常保持 true。
   * @return 启动成功为 true。
   */
  virtual bool Start(bool play = true) = 0;

  /** @brief 停止收包/回放并释放资源。 */
  virtual void Stop() = 0;

  /**
   * @brief 设置串口数据口路径与波特率（仅串口型号）。
   * @param port 如 /dev/ttyUSB0。
   * @param baudRate 数据口波特率。
   * @return 配置被接受为 true。
   */
  virtual bool SetSerialDataPort(const std::string &port, int baudRate) = 0;

  /**
   * @brief 单独设置控制口路径与波特率（OTA、切模式、查表）。默认 2Mbps。
   * @param port 如 /dev/ttyUSB1。
   * @param baudRate 控制口波特率。
   */
  virtual void SetSerialControlPort(const std::string &port,
                                      int baudRate = 2000000) = 0;

  /**
   * @brief 帧时间戳取该帧哪个点的时间。
   * @param timestamp "last_point"或 "first_point"（默认）。
   */
  virtual void SetTimeStampType(const std::string &timestamp) = 0;

  /**
   * @brief 坐标系改为 X 朝前（雷达朝向）、Y 朝左。
   */
  virtual void SetXForwardFlag() = 0;

  /**
   * @brief IMU 线加速度是否从 g 转为 m/s²。false 保持 g。
   */
  virtual void SetGToMs2(bool calGToMs2) = 0;

  /**
   * @brief 点时间戳时钟源。
   * @param lidartime true：雷达扫描时刻（协议解析）；false：该数据包被上位机收到时的系统时间
   *        （gettimeofday；同一包内点通常共用此时刻；离线为回放收包时刻，不是 pcap 帧头时间）。
   */
  virtual void SetLidarTime(bool lidartime) = 0;

  /**
   * @brief 设置输出回波。
   * @param echoNum Echo1 / Echo2 / Echo1|Echo2，默认 Echo1。
   */
  virtual void SetEchoNum(EchoNum echoNum = Echo1) = 0;

  /**
   * @brief 设置点云 frame_id（ROS header / UserPointCloud.header.frame_id）。
   */
  virtual void SetFrameID(const std::string &frameID) = 0;

  /**
   * @brief 主机侧点云旋转外参（绕 X/Y/Z，单位度）。与雷达表内外参无关。
   * @see QueryExtrinsic SetXYZTransVec
   */
  virtual void SetXYZRotateAngle(float x = 0.0, float y = 0.0,
                                 float z = 0.0) = 0;

  /**
   * @brief 主机侧点云平移外参（沿 X/Y/Z，单位米）。
   */
  virtual void SetXYZTransVec(float x = 0.0, float y = 0.0, float z = 0.0) = 0;

  /**
   * @brief 距离过滤，超出 [min, max) 的点不输出，单位米。
   */
  virtual void SetDistanceRange(double min = DBL_MIN, double max = DBL_MAX) = 0;

  /**
   * @brief 水平角度 FOV 过滤，超出 [min, max] 的点不输出，单位度。默认 30–150。
   */
  virtual void SetAngleRange(double min = 30, double max = 150) = 0;

  /**
   * @brief 挂接算法实例。SDK 不接管所有权，调用方负责生命周期。
   */
  virtual void SetLidarAlgo(ILidarAlgo *lidarAlgo) = 0;

  /**
   * @brief XYZIRT 点云 time 字段单位。true=秒，false=微秒。仅 XYZIRT 发布生效。
   */
  virtual void SetPointTimeSec(bool usePointTimeSec) = 0;

  /**
   * @brief 分帧方式。仅 Scope256 / Scope128H：false 按角度，true 按扫描帧计数。
   */
  virtual void SetFrameSplit(bool frameSplit) = 0;

  /**
   * @brief 时间窗分帧（仅 FocusB2）。true 在整百毫秒处分帧；还需网页端开启 time window。
   */
  virtual void SetTimeWindowMode(bool useTimeWindow) = 0;

  /**
   * @brief 是否把原始包通过 OnRawPacket 抛出（ROS UDP msg）。Linux。
   */
  virtual void SetUdpROSmsg(bool useUdpROSmsg) = 0;

  /**
   * @brief 垂直通道抽稀间隔，默认 1（全通道）。大于 1 则间隔采样。
   */
  virtual void SetVerticalSampleInterval(int verticalSampleInterval) = 0;

  /**
   * @brief 查询 DIF 是否新鲜可用。后续 QueryBoardVersion 等建议先调用。
   * @param lidarReadyTimes 连续就绪判定次数，默认 3。
   * @return 已收到 DIF 且时间戳足够新（网口约 200ms，串口约 1s）。
   */
  virtual bool QueryDIFInitStatus(int lidarReadyTimes = 3) = 0;

  /**
   * @brief 从最近 DIF 读取诊断原始值并打印/缓存。建议先 QueryDIFInitStatus。
   */
  virtual void QueryDiagValue() = 0;

  /**
   * @brief 查询外部版本。串口型号（含网口 S24）返回主板/数据板版本，其余带 DIF 版本字段的型号返回 PS/PL。
   * @return 格式化字符串；超时或不支持返回空。
   */
  virtual std::string QueryBoardVersion() = 0;

  /**
   * @brief 查询主板/数据板内部版本（串口型号）。来自 DIF。
   * @return 格式化字符串；超时或不支持返回空。
   */
  virtual std::string QueryInternalBoardVersion() = 0;

  /**
   * @brief 查询 SN。TW360 与 ScopeX2 来自 DIF（ScopeX2 起始字节 244+24，长度 21）；串口型号来自工作参数表。
   * @return SN；超时或不支持返回空。
   */
  virtual std::string QuerySNCode() = 0;

  /**
   * @brief 查询温度（IMU/激光器/SPAD 等，TW360 与串口型号）。来自 DIF。
   * @return 格式化字符串；超时或不支持返回空。
   */
  virtual std::string QueryTempValue() = 0;

  /**
   * @brief 打印最近 DIF 中的网络配置（雷达 IP、主机 IP、网关、子网、PCF/DIF/IMU 端口）。
   *        ScopeX2 从字节 392+56 起，字段顺序与 TW360 相同。
   */
  virtual void QueryNetInfo() = 0;

  /**
   * @brief 读取主机侧 SetXYZ* 变换外参（SDK 解算用），不是雷达表内存储值。
   * @param[out] params x/y/z 米，roll/pitch/yaw 度。
   * @see QueryLidarExtrinsic SetXYZRotateAngle SetXYZTransVec
   */
  virtual void QueryExtrinsic(ExtrinsicParams &params) = 0;

  /**
   * @brief 从 DIF 读取主板/数据板硬件版本。TW360 与串口型号有效。ScopeX2 暂不支持。
   */
  virtual void QueryHardwareVersion(uint32_t &main_hardware_version,
                                    uint32_t &data_hardware_version) = 0;

  /**
   * @brief 阻塞直到 DIF 就绪，返回协议类型。
   */
  virtual int QueryProtocolType() = 0;

  /**
   * @brief 只读访问最近一帧 DeviceInfoFrame。
   */
  virtual const DeviceInfoFrame &GetDiagLastFrame() const = 0;

  /**
   * @brief 当前雷达型号（Create 时传入的 LidarType）。
   */
  virtual LidarType GetLidarType() const = 0;

  /**
   * @brief 当前帧点云是否被判定为无效。
   */
  virtual bool IsFrameInValid() const = 0;

  /**
   * @brief 查询工作模式名称（WORK_MODE / STANDBY_MODE / OTA_MODE 等）。
   *        TW360、ScopeX2 与串口型号，来自 DIF。
   * @return 模式名；超时或不支持返回空。
   */
  virtual std::string QueryWorkMode() = 0;

  /**
   * @brief 设置雷达工作模式（WORK_MODE / LOWENERGY / STANDBY / OTA / RESET 等）。
   * @note 串口型号、网口 TW360 与 ScopeX2。Windows 上网口控制面不可用。
   * @param timeout_ms 等待 ACK 超时。
   */
  virtual bool SetLidarMode(LidarMode mode, int timeout_ms = 3000) = 0;

  /**
   * @brief 读取雷达工作参数表外参。
   * @note 串口：QueryLidarInfo + 解析表。网口仅 TW360。其它型号返回 false。
   * @see QueryExtrinsic 主机侧 SetXYZ* 变换
   */
  virtual bool QueryLidarExtrinsic(ExtrinsicParams &params,
                                   int timeout_ms = 3000) = 0;

  /**
   * @brief 写入雷达工作参数表外参（不是 SetXYZ*）。
   * @note 串口：写表后 RESET 并回读校验。网口仅 TW360。
   */
  virtual bool SetLidarExtrinsic(const ExtrinsicParams &params,
                                 int timeout_ms = 3000) = 0;

  /**
   * @brief 查询当前线束类型（仅串口型号，来自 DIF）。
   */
  virtual bool QueryLidarRingType(uint16_t &ringType,
                                  int timeout_ms = 3000) = 0;

  /**
   * @brief 切换串口雷达线束类型（仅串口型号）。写入后 RESET，不等待恢复、不回读 DIF。
   * @param ringType 线束编码，见 serial_ring_type_config。
   */
  virtual bool SetLidarRingType(uint16_t ringType, int timeout_ms = 3000) = 0;

  /**
   * @brief 读取雷达工作参数表原始字节。
   * @note 串口与网口 TW360。ScopeX2 暂不支持。串口组合 BIN 校验、SN/外参解析依赖此表。
   */
  virtual bool QueryLidarInfo(std::vector<uint8_t> &out_data,
                              int timeout_ms = 3000) = 0;

  /**
   * @brief 写雷达寄存器。仅网口 TW360，串口返回 false。
   */
  virtual bool SetLidarRegister(const RegisterParam &param,
                                int timeout_ms = 3000) = 0;
                  
  /**
   * @brief 设置雷达网络参数（IP/网关/端口等）。网口 TW360 与 ScopeX2，串口返回 false。
   */
  virtual bool SetLidarNetworkConfig(const NetworkConfig &cfg,
                                     int timeout_ms = 3000) = 0;

  /**
   * @brief 启动固件升级，使用默认 UpgradeOptions。
   * @return FirmwareUpdateStatus：0 成功启动/完成语义见枚举；负值为错误（如 -2 校验失败）。
   * @note 串口与网口 TW360。串口需组合 BIN，并已配置控制口。
   */
  virtual int StartUpdateLidar(const std::string &path) = 0;

  /**
   * @brief 启动固件升级。
   * @param path 固件 BIN 路径。串口为一键升级组合包。
   * @param options 超时、重试、硬件版本等；串口会套用控制口配置。
   * @return FirmwareUpdateStatus。
   */
  virtual int StartUpdateLidar(const std::string &path,
                               const UpgradeOptions &options) = 0;

  /**
   * @brief OTA 进度 0–100。未在升级时为 0。
   */
  virtual int GetUpdateProgress() const = 0;

  /**
   * @brief OTA 可读状态（如 Idle / Updating MainBoard / Completed）。
   */
  virtual std::string GetUpdateStatus() const = 0;

  /**
   * @brief 注册 OTA 状态回调（进行中 / 成功 / 各错误码）。
   */
  virtual void SetUpdateCallback(
    std::function<void(FirmwareUpdateStatus)> callback) = 0;

  /**
   * @brief 将收到的原始包写入二进制文件（独立线程）。串口同样录解析后的数据包。
   * @param filename 输出路径。
   * @param durationSeconds 自动停止秒数；0 表示直到 StopUdpRecording。
   */
  virtual bool StartUdpRecording(const std::string &filename,
                                 int durationSeconds = 0) = 0;

  /** @brief 停止录包并关闭文件。 */
  virtual void StopUdpRecording() = 0;

  /**
   * @brief 播放或暂停 PCAP（仅离线）。
   * @param play true 播放，false 暂停。
   */
  virtual void Play(bool play) = 0;

  /**
   * @brief 设置 PCAP 播放倍率（仅离线）。
   * @param rate 倍率，文档支持约 0.5–4，默认 1.0。
   */
  virtual void SetPlayRate(float rate = 1.0) = 0;

  /**
   * @brief 跳转到 PCAP 指定帧（仅离线）。
   * @param index 帧索引。
   */
  virtual void SeekFrame(int index) = 0;

  /** @brief 上位机更新当前帧索引（离线 Seek / 逐帧播放配合使用）。 */
  virtual void UpdateFrame() = 0;

  /**
   * @brief 查询在线/离线模式。
   * @return true 在线（实时收包），false 离线（PCAP）。
   */
  virtual bool GetPlayMode() = 0;

  /**
   * @brief 异步预解析 PCAP（仅离线）。进度走 OnParsePcapProcess。
   * @return 启动解析成功为 true。
   */
  virtual bool StartParsePcap() = 0;

  /** @brief 停止 PCAP 预解析（仅离线）。 */
  virtual void StopParsePcap() = 0;

  /**
   * @brief PCAP 点云总帧数（仅离线，需预解析完成后才准确）。
   */
  virtual int GetPcapFrameNum() = 0;

  /**
   * @brief 声明串口拓扑：true=双口 Mixed，false=单口 Platform。
   * @note 必须在 Start 前调用。双口还需配置数据口与控制口。
   */
  virtual void SetSerialDualPortFlag(bool dualPort = true) = 0;

  /** @brief 当前是否双口串口拓扑。 */
  virtual bool GetSerialDualPortFlag() const = 0;

  /**
   * @brief 双口配置：数据口 + 控制口。
   * @param dataPort 点云/DIF/IMU 数据口。
   * @param controlPort 控制口（查询、外参、OTA）。
   * @param dataBaudRate 数据口波特率，默认 2Mbps。
   * @param controlBaudRate 控制口波特率；0 表示与数据口相同。
   * @note 先 SetSerialDualPortFlag(true)，再调用本接口，最后 Start。
   */
  virtual void SetSerialMixedPortConfig(const std::string &dataPort,
                                        const std::string &controlPort,
                                        int dataBaudRate = 2000000,
                                        int controlBaudRate = 0) = 0;

  /**
   * @brief 转镜 A/B/C 垂直角补偿，单位度。镜面号 0/1/2 对应 a/b/c。
   */
  virtual void SetMirrorVerAngleOffset(float a = 0.0, float b = 0.0,
                                       float c = 0.0) = 0;

  /**
   * @brief 转镜 A/B/C 水平角补偿，单位度。
   */
  virtual void SetMirrorHorAngleOffset(float a = 0.0, float b = 0.0,
                                       float c = 0.0) = 0;

  /**
   * @brief 正/负机芯垂直角补偿，单位度。
   * @param l 正机芯。
   * @param r 负机芯。
   */
  virtual void SetCoreVerAngleOffset(float l = 0.0, float r = 0.0) = 0;

  /**
   * @brief 正/负机芯水平角补偿，单位度。
   */
  virtual void SetCoreHorAngleOffset(float l = 0.0, float r = 0.0) = 0;

  /**
   * @brief 将每帧统计写入 CSV。可在 Start 之前或之后调用，从下一帧开始记录。
   * 再次调用会结束当前会话。同一路径追加写入；文件不存在或为空时才写表头。
   * 列：frame_id,timestamp_sec,timestamp_usec,packet_count,valid_points
   * 时间戳遵循 SetTimeStampType（first_point / last_point）。
   */
  virtual bool StartFrameCsvLog(const std::string &filename) = 0;

  /**
   * @brief 停止 CSV 记录并关闭文件。未开启时调用是安全的。Stop() / 析构也会关闭。
   */
  virtual void StopFrameCsvLog() = 0;

  /**
   * @brief 查询数据口内核 tty 接收队列中尚未被 read 取走的字节数。不消费数据。
   * @return 字节数；非串口型号、数据口未打开或查询失败返回 -1。
   */
  virtual int QueryDataPortPendingTtyRxBytes() = 0;

  /**
   * @brief Scope 升级（Linux）。按 DIF data[11] 选择流程。
   *        Scope128S 传入 tar.gz：可含 MCU 与 PLPS，或只有 PLPS。先升 MCU，断开后重新签证再升 PLPS。
   *        只有 MCU 或两份都没有则失败。ScopeX2 传入 bin，走 TW360 数据板流程。
   *        不改变 StartUpdateLidar 对 TW360 / S360 的行为。
   * @param archive_path Scope128S 为 tar.gz，ScopeX2 为 bin
   * @param private_key_path TCP 签证私钥；空则按安装目录、环境变量或当前目录查找 upper_private.pem
   * @param extract_dir 临时解压目录的父目录。空则用压缩包所在目录。
   *        实际解压在其下的 tanway_scope_ota_XXXXXX，升级返回前删除，不改动该目录里原有文件。
   */
  virtual int StartUpdateLidarPackage(
    const std::string &archive_path,
    const std::string &private_key_path = "",
    const std::string &extract_dir = "") = 0;

  /**
   * @brief 双口点云组帧空闲超时的额外等待。
   * @param timeoutMarginUs 单位微秒。小于等于 0 表示不再额外等待。
   *        未调用时默认为 50000（50ms）。请在 Start 前设置。
   */
  virtual void SetDoublePortPcfFrameTimeoutMargin(int timeoutMarginUs) = 0;

  /**
   * @brief TW360 子帧切分，大约 100Hz。默认关闭。
   *        帧号变化就切；包号不超过 450 时，每跨过一个 50 的倍数切一次。
   *        包号大于 450 只等帧号变化。非 TW360 调用会被忽略。须在收包前调用。
   */
  virtual void SetTW360SubFrameSplit(bool enable) = 0;
};

} // namespace tanway
