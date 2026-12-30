#pragma once
#include "Exception.h"
#include "Export.h"
#include "user_define.h"
#ifdef __linux__
#include "PackageList.h"
#endif
#include <cfloat>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace tanway {
class ILidarAlgo;

namespace TestLog {
constexpr uint32_t None = 0;
constexpr uint32_t XyzAll = 1u << 0;
constexpr uint32_t DecodeTime = 1u << 1;
}

/**
 * @brief Interface that is used to callback the Tanway Lidar PointCloud data
 * and access basic information of the device.
 */
class TANWAY_API_EXPORT ILidarObserver {
public:
  /**
   * OnPointCloud callback the pointcloud data to the user
   */
  virtual void OnPointCloud(const LidarInfo &lidarInfo,
                            const UserPointCloud &pointCloud) = 0;
  /**
   * OnIMU callback the imu data to the user
   */
  virtual void OnIMU(const LidarInfo &lidarInfo, const IMUData &imu) = 0;
  /**
   * OnException callback the error information in the lidar device
   */
  virtual void OnException(const LidarInfo &lidarInfo, const Exception &e) = 0;
  /**
   * OnDeviceInfoFrame callback the lidar device information data to the user
   */
  virtual void OnDeviceInfoFrame(const LidarInfo &lidarInfo,
                                 const DeviceInfoFrame &deviceInfoFrame) = 0;
  /**
   * OnParsePcapProcess callback the pcap analyze progress information, if
   * process equal to 100, it parse done
   */
  virtual void OnParsePcapProcess(const LidarInfo &lidarInfo, int process,
                                  uint64_t frame, uint64_t stamp) = 0;
  /**
   * OnRawPacket callback the Udp data to the user
   */
#ifdef __linux__
  virtual void OnRawPacket(const UDPPackage::Ptr &udp) = 0;
#endif
  /**
   * OnDiagLog callback the diagnostic information of the lidar into the log
   */
#ifdef _WIN32
  virtual void OnDiagLog(const std::string &msg) = 0;
#endif
  /**
   * OnSerialRingTypeApplied callback when serial lidar ring type is applied
   * from DIF (fires once per ring type change).
   */
  virtual void OnSerialRingTypeApplied(const LidarInfo &lidarInfo,
                                       const std::string &label) {
  }

protected:
  virtual ~ILidarObserver() {
  }
};

/**
 * @brief Interface that is used to connect the Tanway Lidar.
 * Virtual order must match public/ILidarDevice.h.
 */
class TANWAY_API_EXPORT ILidarDevice {
public:
  /**
   * @brief Create the lidar device.
   * @param [in] lidarIPOrPcapPath lidar IP address or pcap path.
   * @param [in] hostIPOrLidarIPForFilter host IP or pcap lidar IP for filter.
   * @param [in] pointcloudPort point cloud port number.
   * @param [in] DIFPort device information port number.
   * @param [in] IMUPort device IMU port number.
   * @param [in] lidarObserver the instance of ILidarObserver
   * @param [in] lidarType lidar type.
   * @param [in] repeat play the pcap, only offline mode takes effect.
   * @return the instance of the lidar device.
   */
  static std::unique_ptr<ILidarDevice>
  Create(const std::string &lidarIPOrPcapPath,
         const std::string &hostIPOrLidarIPForFilter, int pointcloudPort,
         int DIFPort, ILidarObserver *lidarObserver, LidarType lidarType,
         bool repeat = false, int lidarID = 0, int IMUPort = 5900);

  virtual ~ILidarDevice() {};

  /**
   * @brief Get the version of the sdk
   */
  static std::string VersionNumber();
  /**
   * @brief Get the debug string of the sdk
   */
  static std::string DebugString();

  /**
   * @brief Set Ros sdk version
   * @param [in] rosSDKVersion The version number of the ROS SDK, in string format (e.g., "3.0.23-alpha3").
   */
  virtual void SetRosSDKVersion(std::string rosSDKVersion) = 0;

  /**
   * @brief Set the editable config directory (must contain algo_table.json).
   * Call before Create / ILidarAlgo::Create. Missing dir, missing file, or
   * invalid JSON returns false; no fallback to cwd.
   */
  static bool SetConfigDirectory(const std::string &dir);
  static std::string GetConfigDirectory();

  /**
   * @brief Initialize rotating file log (default tw_log.log in cwd).
   * @param log_level Level string, e.g. "info" / "debug" / "error".
   * @param log_file Log file name.
   * @param log_size Max size of one log file in bytes (launch LogSize).
   * @param log_number Number of rotating backup files (launch LogNumber).
   */
  static void InitLog(const std::string &log_level, const std::string &log_file,
                      int log_size, int log_number);

  /**
   * @brief Write one line into the SDK log file (same logger as InitLog).
   * Call InitLog first; otherwise this is a no-op. Does not require Create().
   * @param message Log text.
   * @param log_level trace / debug / info / warn / error / fatal. Default info.
   */
  static void WriteLog(const std::string &message,
                       const std::string &log_level = "info");

  /**
   * @brief Enable custom dump channels (overwrite). Default 0 (none).
   * Combine with | : SetTestLog(TestLog::XyzAll | TestLog::DecodeTime).
   * Still requires InitLog and a log level that can emit the dump (trace).
   */
  static void SetTestLog(uint32_t logs);
  static uint32_t GetTestLog();

  /**
   * @brief Set log level based on user input string
   */
  virtual void SetLogLevel(const std::string &log_level) = 0;

  /**
   * @brief Start the lidar device.
   * @param [in] whether play point cloud, if set false, it only start the
   * lidar device and no point cloud data will callback, only offline mode takes
   * effect.
   * @return true if start the lidar device succeed.
   */
  virtual bool Start(bool play = true) = 0;

  /**
   * @brief Stop the lidar device.
   */
  virtual void Stop() = 0;

  /**
   * @brief Set data port serial path and baud rate (serial lidar types only).
   */
  virtual bool SetSerialDataPort(const std::string &port, int baudRate) = 0;

  /**
   * @brief Set serial control port (/dev/ttyUSB1) for OTA/mode set; baud default 2Mbps.
   */
  virtual void SetSerialControlPort(const std::string &port,
                                      int baudRate = 2000000) = 0;

  /**
   * @brief Set the timestamp type for each frame
   */
  virtual void SetTimeStampType(const std::string &timestamp) = 0;

  /**
   * @brief Set the x-axis to point forward (the direction the lidar is facing)
   * and the y-axis to point left
   */
  virtual void SetXForwardFlag() = 0;

  /**
   * @brief Assign a value to the variable 'Convert to m/s ² when determining whether to calculate IMU linear acceleration'
   */
  virtual void SetGToMs2(bool calGToMs2) = 0;

  /**
   * @brief Set whether to use LiDAR time
   */
  virtual void SetLidarTime(bool lidartime) = 0;

  /**
   * @brief Set the lidar echo num.
   * @param [in] Echo1 Echo2 or Echo1|Echo2
   */
  virtual void SetEchoNum(EchoNum echoNum = Echo1) = 0;

  /**
   * @brief Set the point cloud frame id.
   * @param [in] frame ID
   */
  virtual void SetFrameID(const std::string &frameID) = 0;

  /**
   * @brief Set the point cloud rotate angle.
   * @param [in] rotate around the x-axis angle, degree
   * @param [in] rotate around the y-axis angle, degree
   * @param [in] rotate around the z-axis angle, degree
   */
  virtual void SetXYZRotateAngle(float x = 0.0, float y = 0.0,
                                 float z = 0.0) = 0;

  /**
   * @brief Set the point cloud translation vector.
   * @param [in] translate along the x-axis, meters
   * @param [in] translate along the y-axis, meters
   * @param [in] translate along the z-axis, meters
   */
  virtual void SetXYZTransVec(float x = 0.0, float y = 0.0, float z = 0.0) = 0;

  /**
   * @brief Set point cloud distance filtering range [min, max)
   * @param [in] min distance, meters
   * @param [in] max distance, meters
   */
  virtual void SetDistanceRange(double min = DBL_MIN, double max = DBL_MAX) = 0;

  /**
   * @brief Set point cloud horizontal angle filtering range [min, max]
   * @param [in] min angle, degree
   * @param [in] max angle, degree
   */
  virtual void SetAngleRange(double min = 30, double max = 150) = 0;

  /**
   * @brief Set the lidar algorithm
   */
  virtual void SetLidarAlgo(ILidarAlgo *lidarAlgo) = 0;

  /**
   * @brief Set whether the time field is in seconds. Only effective when publishing point clouds as XYZIRT type
   */
  virtual void SetPointTimeSec(bool usePointTimeSec) = 0;

  /**
   * @brief Set framing mode
   */
  virtual void SetFrameSplit(bool frameSplit) = 0;

  /**
   * @brief Set whether to use time frame mode
   */
  virtual void SetTimeWindowMode(bool useTimeWindow) = 0;

  /**
   * @brief Assign a value to the variable 'Determine whether UDP needs to be sent as ROS msg'
   */
  virtual void SetUdpROSmsg(bool useUdpROSmsg) = 0;

  /**
   * @brief Assign a value to the variable that controls the filtering interval of the vertical sampling channel
   */
  virtual void SetVerticalSampleInterval(int verticalSampleInterval) = 0;

  /**
   * @brief Query DIF information reception status
   */
  virtual bool QueryDIFInitStatus(int lidarReadyTimes = 3) = 0;

  /**
   * @brief Query diagnostic raw values
   */
  virtual void QueryDiagValue() = 0;

  /**
   * @brief Query the external version from DIF. Serial models return MB/DB names; other models with a version field return PS/PL.
   * @return formatted string, or empty on timeout / unsupported type
   */
  virtual std::string QueryBoardVersion() = 0;

  /**
   * @brief Query the MB and DB internal version numbers (serial models). From DIF.
   * @return formatted string, or empty on timeout / unsupported type
   */
  virtual std::string QueryInternalBoardVersion() = 0;

  /**
   * @brief Query radar SN. TW360 and ScopeX2 from DIF (ScopeX2 starts at byte 244+24, length 21); serial models from the work-param table.
   * @return SN string, or empty on timeout / unsupported type
   */
  virtual std::string QuerySNCode() = 0;

  /**
   * @brief Query IMU temperature, laser temperature, SPAD temperature (only applicable to TW360 model)
   * @return formatted string, or empty on timeout / unsupported type
   */
  virtual std::string QueryTempValue() = 0;

  /**
   * @brief Query network configuration from the latest DIF. ScopeX2 starts at byte 392+56, same field order as TW360.
   */
  virtual void QueryNetInfo() = 0;

  /**
   * @brief Query host-side extrinsic (SetXYZ* transform). Radar table extrinsic is QueryLidarExtrinsic.
   */
  virtual void QueryExtrinsic(ExtrinsicParams &params) = 0;

  /**
   * @brief Read the main hardware version and data hardware version from the device information
   */
  virtual void QueryHardwareVersion(uint32_t &main_hardware_version,
                                    uint32_t &data_hardware_version) = 0;

  /**
   * @brief Wait for the initialization of the LiDAR device to complete, then read and return the protocol type of the device
   */
  virtual int QueryProtocolType() = 0;

  /**
   * @brief Provide readable access to DeviceInfoFrame structure instances, non modifiable
   */
  virtual const DeviceInfoFrame &GetDiagLastFrame() const = 0;

  /**
   * @brief Get the lidar type
   */
  virtual LidarType GetLidarType() const = 0;

  /**
   * @brief Accessing private members' invalid point cloud data '
   */
  virtual bool IsFrameInValid() const = 0;

  /**
   * @brief Query radar working mode. TW360, ScopeX2 and serial models, from DIF.
   * @return mode name, or empty on timeout / unsupported type
   */
  virtual std::string QueryWorkMode() = 0;

  virtual bool SetLidarMode(LidarMode mode, int timeout_ms = 3000) = 0;
  virtual bool QueryLidarExtrinsic(ExtrinsicParams &params,
                                   int timeout_ms = 3000) = 0;
  virtual bool SetLidarExtrinsic(const ExtrinsicParams &params,
                                 int timeout_ms = 3000) = 0;
  virtual bool QueryLidarRingType(uint16_t &ringType,
                                  int timeout_ms = 3000) = 0;
  virtual bool SetLidarRingType(uint16_t ringType, int timeout_ms = 3000) = 0;
  virtual bool QueryLidarInfo(std::vector<uint8_t> &out_data,
                              int timeout_ms = 3000) = 0;
  virtual bool SetLidarRegister(const RegisterParam &param,
                                int timeout_ms = 3000) = 0;
  virtual bool SetLidarNetworkConfig(const NetworkConfig &cfg,
                                     int timeout_ms = 3000) = 0;
  virtual int StartUpdateLidar(const std::string &path) = 0;
  virtual int StartUpdateLidar(const std::string &path,
                               const UpgradeOptions &options) = 0;
  virtual int GetUpdateProgress() const = 0;
  virtual std::string GetUpdateStatus() const = 0;
  virtual void SetUpdateCallback(
    std::function<void(FirmwareUpdateStatus)> callback) = 0;

  /**
   * @brief Start an independent thread to continuously write the received UDP data to a binary file, where filename is the write path
   * @param durationSeconds stop automatically after N seconds; 0 means until StopUdpRecording
   */
  virtual bool StartUdpRecording(const std::string &filename,
                                 int durationSeconds = 0) = 0;

  /**
   * @brief Stop continuously receiving binary file writing threads, release file resources, and clean up flag parameters
   */
  virtual void StopUdpRecording() = 0;

  /**
   * @brief Play or pause the pcap, only offline mode takes effect.
   * @param [in] true is play
   */
  virtual void Play(bool play) = 0;

  /**
   * @brief Set the pcap play rate.
   * @param [in] the play rate of the pcap
   */
  virtual void SetPlayRate(float rate = 1.0) = 0;

  /**
   * @brief Seek frame num, only offline mode takes effect.
   * @param [in] the frame index of the pcap
   */
  virtual void SeekFrame(int index) = 0;

  /**
   * @brief The upper computer updates the index of the current frame.
   */
  virtual void UpdateFrame() = 0;

  /**
   * @brief Online or offline mode
   * @return true if lidar device is in online mode.
   */
  virtual bool GetPlayMode() = 0;

  /**
   * @brief Start parse the pcap, it is asynchronous operation, only offline
   * mode takes effect.
   * @return true if parse succeed.
   */
  virtual bool StartParsePcap() = 0;

  /**
   * @brief Stop parse the pcap, only offline mode takes effect.
   */
  virtual void StopParsePcap() = 0;

  /**
   * @brief Get total number of point cloud frames of the pcap, only offline
   * mode takes effect.
   */
  virtual int GetPcapFrameNum() = 0;

  /**
   * @brief Declare serial topology: true=dual(Mixed), false=single(Platform).
   * @note Must be called before Start(); dual also needs data/control ports.
   */
  virtual void SetSerialDualPortFlag(bool dualPort = true) = 0;
  virtual bool GetSerialDualPortFlag() const = 0;

  /**
   * @brief Mixed dual-port config: data port + control port.
   * @note Call SetSerialDualPortFlag(true) first; baud defaults are 2Mbps.
   */
  virtual void SetSerialMixedPortConfig(const std::string &dataPort,
                                        const std::string &controlPort,
                                        int dataBaudRate = 2000000,
                                        int controlBaudRate = 0) = 0;

  /**
   * @brief Set the lidar mirror abc vertical angle offset.
   * @param [in] mirror a vertical angle offset, degree
   * @param [in] mirror b vertical angle offset, degree
   * @param [in] mirror c vertical angle offset, degree
   */
  virtual void SetMirrorVerAngleOffset(float a = 0.0, float b = 0.0,
                                       float c = 0.0) = 0;

  /**
   * @brief Set the lidar mirror abc horizontal angle offset.
   * @param [in] mirror a horizontal angle offset, degree
   * @param [in] mirror b horizontal angle offset, degree
   * @param [in] mirror c horizontal angle offset, degree
   */
  virtual void SetMirrorHorAngleOffset(float a = 0.0, float b = 0.0,
                                       float c = 0.0) = 0;

  /**
   * @brief Set the lidar core vertical angle offset.
   * @param [in] left core vertical angle offset, degree
   * @param [in] right core vertical angle offset, degree
   */
  virtual void SetCoreVerAngleOffset(float l = 0.0, float r = 0.0) = 0;

  /**
   * @brief Set the lidar core horizontal angle offset.
   * @param [in] left core horizontal angle offset, degree
   * @param [in] right core horizontal angle offset, degree
   */
  virtual void SetCoreHorAngleOffset(float l = 0.0, float r = 0.0) = 0;

  /**
   * @brief Start writing per-frame stats to a CSV file.
   * Can be called before or after Start(); recording begins on the next frame.
   * Calling again closes the current session. Same path appends; missing or
   * empty file gets a header.
   * Columns: frame_id,timestamp_sec,timestamp_usec,packet_count,valid_points
   * Timestamp follows SetTimeStampType (first_point / last_point).
   */
  virtual bool StartFrameCsvLog(const std::string &filename) = 0;

  /**
   * @brief Stop CSV logging, flush and close the file.
   * Safe to call when logging is not active. Also invoked by Stop() / destructor.
   */
  virtual void StopFrameCsvLog() = 0;

  /**
    * @brief Query the number of bytes still waiting in the data port's kernel tty receive queue that have not yet been consumed by read.
    * @return The byte count. Returns -1 if the device is not a serial model, the data port is not open, or the query fails.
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
   * @brief Extra wait added to the dual-port point-cloud frame idle timeout.
   * @param timeoutMarginUs microseconds. Non-positive values mean no extra wait.
   *        Default is 50000 (50ms) when this function is not called.
   *        Set it before Start().
   */
  virtual void SetDoublePortPcfFrameTimeoutMargin(int timeoutMarginUs) = 0;

  /**
   * @brief TW360 sub-frame split, about 100Hz. Off by default.
   *        Split when the frame number changes, or when the packet number
   *        crosses a new multiple of 50 up to 450. Ignored unless the device
   *        is TW360. Call before packets arrive.
   */
  virtual void SetTW360SubFrameSplit(bool enable) = 0;
};

} // namespace tanway
