#include "TW360Communicator.h"
#include "communicator/ota/LidarOta.h"
#include "ControlSession.h"
#include "communicator/transport/UdpControlTransport.h"

#include <condition_variable>
#include <deque>
#include <thread>

#include <sstream>

namespace tanway {

struct TW360Communicator::Worker {
  using Job = std::function<void(ControlSession &)>;

  explicit Worker(std::unique_ptr<IControlTransport> transport)
      : session(std::move(transport), ControlSession::Protocol::TW360) {}

  void Start(const std::shared_ptr<Worker> &state) {
    thread = std::thread([state] { state->Run(); });
  }

  void Post(Job job) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      jobs.push_back(std::move(job));
    }
    ready.notify_one();
  }

  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping = true;
    }
    ready.notify_one();
    if (!thread.joinable()) return;
    if (thread.get_id() == std::this_thread::get_id()) thread.detach();
    else thread.join();
  }

  ControlSession session;

private:
  void Run() {
    for (;;) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock, [this] { return stopping || !jobs.empty(); });
        if (stopping) return;
        job = std::move(jobs.front());
        jobs.pop_front();
      }
      try {
        job(session);
      } catch (const std::exception &error) {
        UnifiedLog("TW_ERR", std::string("TW360 control callback failed: ") + error.what());
      }
    }
  }

  std::mutex mutex;
  std::condition_variable ready;
  std::deque<Job> jobs;
  std::thread thread;
  bool stopping = false;
};

TW360Communicator::TW360Communicator() = default;

TW360Communicator::~TW360Communicator() {
  if (worker_) worker_->Stop();
}

TW360Communicator::FirmwareUpdateStatus
TW360Communicator::MapNetworkFirmwareStatus(int status) {
  return static_cast<FirmwareUpdateStatus>(status);
}

void TW360Communicator::SetLidarExtrinsic(ExtrinsicParams params,
                                            std::function<void(bool)> callback) {
  SetLidarParam<ExtrinsicParams>(
    params,
    [this](const ExtrinsicParams &p) { return ProcessExtrinsicParams(p); },
    callback, "SetLidarExtrinsic");
}

void TW360Communicator::QueryLidarExtrinsic(
  std::function<void(bool, ExtrinsicParams)> callback) {
  QueryLidarInfo(
    [callback](bool success, const std::vector<uint8_t> &data) {
      ExtrinsicParams params{};
      const bool ok =
        success && ParseExtrinsicFromWorkParams(data, params);
      if (callback) {
        callback(ok, ok ? params : ExtrinsicParams{});
      }
    });
}

void TW360Communicator::SetLidarNetworkConfig(
  NetworkConfig params, std::function<void(bool)> callback) {
  SetLidarParam<NetworkConfig>(
    params,
    [this](const NetworkConfig &p) { return ProcessNetworkConfig(p); },
    callback, "SetLidarNetworkConfig");
}

void TW360Communicator::SetLidarMode(LidarMode mode,
                                       std::function<void(bool)> callback) {
  auto ctx = std::make_shared<RequestContext>();
  (void)ctx;

  std::lock_guard<std::mutex> lock(mutex_);

  uint8_t mainCmd = 0xA0;
  uint8_t subCmd = 0x51;
  uint8_t cmdParam = 0x04;
  uint8_t cmdContent = 0x00;
  switch (mode) {
  case LidarMode::WORK_MODE:
    cmdContent = 0x00;
    break;
  case LidarMode::LOWENERGY_MODE:
    cmdContent = 0x03;
    break;
  case LidarMode::STANDBY_MODE:
    cmdContent = 0x04;
    break;
  case LidarMode::OTA_MODE:
    cmdContent = 0x05;
    break;
  case LidarMode::RESET:
    cmdParam = 0x01;
    break;
  default:
    cmdContent = 0x00;
    break;
  }

  std::vector<uint8_t> requestFrame =
    ControlProtocol::BuildRequestFrame(mainCmd, subCmd, cmdParam, cmdContent);
  std::ostringstream oss;
  oss << "Attempting to set LiDAR mode to: " << mode;
  UnifiedLog("TW_INFO", oss.str());
  SendAndWaitForAckAsync(requestFrame, callback, "SetLidarMode",
                         RETRY_INTERVAL_MS_REQUEST, MAX_RETRIES_REQUEST);
}

int TW360Communicator::StartUpdateLidar(const std::string &path,
                                          uint32_t ps_hardware_version,
                                          uint32_t pl_hardware_version) {
  if (!network_ota_ || !worker_) {
    UnifiedLog("TW_ERR", std::string("Network OTA is not initialized"));
    return -1;
  }
  if (update_callback_) {
    network_ota_->SetCallback(
      [this](NetworkOta::FirmwareUpdateStatus status) {
        if (update_callback_) {
          update_callback_(MapNetworkFirmwareStatus(status));
        }
      });
  }
  return network_ota_->Start(
    path, ps_hardware_version, pl_hardware_version,
    [this](LidarMode mode, std::function<void(bool)> cb) {
      SetLidarMode(mode, std::move(cb));
    });
}

int TW360Communicator::StartUpdateDataBoard(const std::string &path,
                                              uint32_t pl_hardware_version) {
  if (!network_ota_ || !worker_) {
    UnifiedLog("TW_ERR", std::string("Network OTA is not initialized"));
    return -1;
  }
  if (update_callback_) {
    network_ota_->SetCallback(
      [this](NetworkOta::FirmwareUpdateStatus status) {
        if (update_callback_) {
          update_callback_(MapNetworkFirmwareStatus(status));
        }
      });
  }
  return network_ota_->StartPlOnly(
    path, pl_hardware_version,
    [this](LidarMode mode, std::function<void(bool)> cb) {
      SetLidarMode(mode, std::move(cb));
    });
}

int TW360Communicator::GetUpdateProgress() const {
  if (network_ota_) {
    return network_ota_->GetProgress();
  }
  return 0;
}

std::string TW360Communicator::GetUpdateStatus() const {
  if (network_ota_) {
    return network_ota_->GetStatus();
  }
  return "Idle";
}

void TW360Communicator::SetUpdateCallback(
  std::function<void(FirmwareUpdateStatus)> callback) {
  update_callback_ = std::move(callback);
  if (network_ota_) {
    network_ota_->SetCallback(
      [this](NetworkOta::FirmwareUpdateStatus status) {
        if (update_callback_) {
          update_callback_(MapNetworkFirmwareStatus(status));
        }
      });
  }
}

void TW360Communicator::QueryLidarInfo(
  std::function<void(bool, const std::vector<uint8_t> &)> callback) {
  uint8_t mainCmd = 0xA4;
  uint8_t subCmd = 0x02;

  std::vector<uint8_t> requestFrame =
    ControlProtocol::BuildRequestFrame(mainCmd, subCmd);

  SendAndWaitForAckAsync(requestFrame, callback, "QueryLidarInfo", 2000,
                         AckMode::DATA_STREAM);
}

void TW360Communicator::SetLidarRegister(RegisterParam params,
                                           std::function<void(bool)> callback) {
  SetLidarParam<RegisterParam>(
    params,
    [this](const RegisterParam &p) { return ProcessRegisterParam(p); },
    [this, callback](bool set_success) {
      if (!set_success) {
        if (callback) {
          callback(false);
        }
        return;
      }
      auto reset_frame =
        ControlProtocol::BuildRequestFrame(0xA0, 0x51, 0x01, 0x00);
      SendAndWaitForAckAsync(
        reset_frame,
        [callback](bool reset_success) {
          if (callback) {
            callback(reset_success);
          }
        },
        "RestartLidar", RETRY_INTERVAL_MS_REQUEST, MAX_RETRIES_REQUEST);
    },
    "SetLidarRegister");
}

std::shared_ptr<TW360Communicator>
TW360Communicator::Create(const std::string &local_ip, int local_send_port,
                            int local_receive_port, const std::string &lidar_ip,
                            int max_retries, int retry_interval_ms) {
  auto comm = std::shared_ptr<TW360Communicator>(new TW360Communicator());
  if (local_send_port <= 0 || local_send_port > 65535 ||
      local_receive_port < 0 || local_receive_port > 65535) return nullptr;
  auto transport = std::make_unique<UdpControlTransport>(
      local_ip, static_cast<uint16_t>(local_receive_port), lidar_ip,
      static_cast<uint16_t>(local_send_port), UdpControlTransport::ReceiveMode::Datagram,
      max_retries, retry_interval_ms);
  comm->worker_ = std::make_shared<Worker>(std::move(transport));
  if (!comm->worker_->session.Open()) {
    UnifiedLog("TW_ERR", "Failed to open TW360 control UDP socket");
    return nullptr;
  }
  comm->network_ota_ = std::make_unique<NetworkOta>(*comm);
  try {
    comm->worker_->Start(comm->worker_);
  } catch (const std::system_error &error) {
    UnifiedLog("TW_ERR", std::string("Failed to start TW360 control worker: ") + error.what());
    return nullptr;
  }
  return comm;
}

void TW360Communicator::SendAndWaitForAckAsync(const std::vector<uint8_t> &frame,
                                               std::function<void(bool)> callback,
                                               const std::string &description,
                                               int timeout_ms, int max_retries) {
  (void)description;
  const auto self = shared_from_this();
  worker_->Post([self, frame, callback = std::move(callback), timeout_ms, max_retries]
                (ControlSession &session) {
    const bool ok = session.SendAndWaitForAck(frame, timeout_ms, max_retries);
    if (callback) callback(ok);
  });
}

void TW360Communicator::SendAndWaitForAckAsync(
    const std::vector<uint8_t> &frame,
    std::function<void(bool, const std::vector<uint8_t> &)> callback,
    const std::string &description, int timeout_ms, AckMode mode) {
  (void)description;
  const auto self = shared_from_this();
  worker_->Post([self, frame, callback = std::move(callback), timeout_ms, mode]
                (ControlSession &session) {
    std::vector<uint8_t> data;
    const bool ok = mode == AckMode::DATA_STREAM
      ? session.ReadParameterTable(frame, data, timeout_ms, 0)
      : session.SendAndWaitForAck(frame, timeout_ms, 0, 0, false);
    if (callback) callback(ok, data);
  });
}

} // namespace tanway
