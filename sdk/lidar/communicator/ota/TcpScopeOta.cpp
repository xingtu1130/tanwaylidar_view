#include "TcpScopeOta.h"

#include "common.h"
#include "utils.h"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <netinet/in.h>
#include <openssl/aes.h>
#include <openssl/obj_mac.h>
#include <openssl/pem.h>
#include <openssl/rsa.h>
#include <openssl/sha.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace tanway {
namespace {

constexpr int kOtaPort = 4000;
constexpr int kIoTimeoutMs = 5000;
constexpr int kFlashWaitMs = 400000;

// 与上位机 send_cmd_st / recv_cmd_st 布局一致（自然对齐，总长固定）。
struct SendCmd {
  uint16_t cmd_flags;
  uint16_t package_cnt;
  uint16_t package_squen;
  uint16_t cmd_datalen;
  uint8_t cmd_type;
  uint8_t param_type;
  uint8_t reserve[10];
  uint8_t param_data[1024];
  uint32_t cmd_crc;
};

struct RecvCmd {
  uint8_t cmd_flags;
  uint8_t response_flags;
  uint16_t package_cnt;
  uint16_t package_squen;
  uint16_t response_len;
  uint8_t cmd_type;
  uint8_t param_type;
  uint8_t reserve[5];
  uint8_t exe_result;
  uint8_t progress_marker;
  uint8_t response_data[1023];
  uint32_t response_crc;
};

static_assert(sizeof(SendCmd) == 1048, "send frame size drifted from host OTA");
static_assert(sizeof(RecvCmd) == 1044, "recv frame size drifted from host OTA");

constexpr uint8_t kCmdTest = 0x11;
constexpr uint8_t kCmdOta = 0x22;
constexpr uint8_t kCmdEnd = 0xFF;
constexpr uint8_t kVisa = 0xFD;
constexpr uint8_t kProgress = 0x00;
constexpr uint8_t kSuccess = 0xFF;
constexpr uint8_t kFault = 0xFE;
constexpr uint8_t kExeOk = 0x00;
constexpr uint8_t kVisaOk = 0x22;
constexpr uint8_t kVisaFail = 0x36;
constexpr uint8_t kRecvFail = 0x32;
constexpr uint8_t kMcuFail = 0x37;

class TcpConn {
public:
  ~TcpConn() {
    if (fd_ >= 0) {
      close(fd_);
    }
  }

  bool Connect(const std::string &ip, int port, std::string *error) {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (fd_ < 0) {
      *error = "create socket failed";
      return false;
    }
    const int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
      *error = "invalid lidar ip";
      return false;
    }
    const int rc = connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
    if (rc < 0 && errno != EINPROGRESS) {
      *error = "connect failed";
      return false;
    }
    fd_set wset;
    FD_ZERO(&wset);
    FD_SET(fd_, &wset);
    timeval tv{kIoTimeoutMs / 1000, (kIoTimeoutMs % 1000) * 1000};
    if (select(fd_ + 1, nullptr, &wset, nullptr, &tv) <= 0) {
      *error = "connect timeout";
      return false;
    }
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    getsockopt(fd_, SOL_SOCKET, SO_ERROR, &so_error, &len);
    if (so_error != 0) {
      *error = "connect rejected";
      return false;
    }
    fcntl(fd_, F_SETFL, flags);
    timeval io{kIoTimeoutMs / 1000, (kIoTimeoutMs % 1000) * 1000};
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &io, sizeof(io));
    setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &io, sizeof(io));
    return true;
  }

  bool SendAll(const void *data, size_t n) {
    const auto *p = static_cast<const uint8_t *>(data);
    size_t sent = 0;
    while (sent < n) {
      const ssize_t r = send(fd_, p + sent, n - sent, MSG_NOSIGNAL);
      if (r < 0 && errno == EINTR) {
        continue;
      }
      if (r <= 0) {
        return false;
      }
      sent += static_cast<size_t>(r);
    }
    return true;
  }

  bool RecvAll(void *data, size_t n, int timeout_ms) {
    timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    auto *p = static_cast<uint8_t *>(data);
    size_t got = 0;
    while (got < n) {
      const ssize_t r = recv(fd_, p + got, n - got, 0);
      if (r < 0 && errno == EINTR) {
        continue;
      }
      if (r <= 0) {
        return false;
      }
      got += static_cast<size_t>(r);
    }
    return true;
  }

private:
  int fd_ = -1;
};

void StampCrc(SendCmd *cmd) {
  cmd->cmd_crc = calc_crc(0, reinterpret_cast<uint8_t *>(cmd), sizeof(SendCmd) - 4);
}

bool Sha256File(const std::string &path, unsigned char hash[SHA256_DIGEST_LENGTH],
                std::string *error) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    *error = "failed to open firmware";
    return false;
  }
  SHA256_CTX ctx;
  SHA256_Init(&ctx);
  char buf[4096];
  while (in) {
    in.read(buf, sizeof(buf));
    if (in.gcount() > 0) {
      SHA256_Update(&ctx, buf, static_cast<size_t>(in.gcount()));
    }
  }
  SHA256_Final(hash, &ctx);
  return true;
}

// 上位机 rsa.cpp 的 sign() 参数是 char*，sizeof 在 64 位下是 8。
// 雷达验签同样只取摘要前 8 字节。签完整 32 字节会被拒绝。
constexpr unsigned int kVisaDigestBytes = 8;

bool SignDigest(const unsigned char *digest, const std::string &pem,
                std::vector<uint8_t> *out, std::string *error) {
  FILE *fp = fopen(pem.c_str(), "r");
  if (!fp) {
    *error = "private key not found: " + pem;
    return false;
  }
  RSA *rsa = PEM_read_RSAPrivateKey(fp, nullptr, nullptr, nullptr);
  fclose(fp);
  if (!rsa) {
    *error = "failed to parse private key";
    return false;
  }
  std::vector<uint8_t> sig(static_cast<size_t>(RSA_size(rsa)));
  unsigned int sig_len = 0;
  const int ok = RSA_sign(NID_sha256, digest, kVisaDigestBytes, sig.data(),
                          &sig_len, rsa);
  RSA_free(rsa);
  if (ok != 1 || sig_len == 0 || sig_len > sig.size()) {
    *error = "RSA sign failed";
    return false;
  }
  sig.resize(sig_len);
  *out = std::move(sig);
  return true;
}

int ProgressOf(uint8_t marker) {
  switch (marker) {
  case 0x20: return 10;
  case 0x21: return 20;
  case 0x22: return 30;
  case 0x23: return 40;
  case 0x24: return 50;
  case 0x25: return 60;
  case 0x26: return 70;
  case 0x27: return 80;
  case 0x28: return 90;
  case 0x29: return 100;
  default: return -1;
  }
}

bool SendAndMaybeRecv(TcpConn *tcp, SendCmd *cmd, RecvCmd *resp, bool wait_resp,
                      std::string *error) {
  StampCrc(cmd);
  if (!tcp->SendAll(cmd, sizeof(*cmd))) {
    *error = "send failed";
    return false;
  }
  if (!wait_resp) {
    return true;
  }
  if (!tcp->RecvAll(resp, sizeof(*resp), kIoTimeoutMs)) {
    *error = "no response from lidar";
    return false;
  }
  return true;
}

// MCU 传输只认 0x00。0x37 结束本次 OTA，其它值也视为本段失败。
// PLPS 保持原逻辑：只有 0x32 拒绝本包。返回 0 表示可以继续发。
int FirmwareReplyError(const RecvCmd &resp, bool mcu_reply, const char *why,
                       std::string *error) {
  if (mcu_reply) {
    if (resp.exe_result == kMcuFail) {
      *error = "MCU update rejected";
      return ERR_DEVICE_RESPONSE;
    }
    if (resp.exe_result != kExeOk) {
      *error = why;
      return ERR_SENDING_DATA;
    }
    return 0;
  }
  if (resp.exe_result == kRecvFail) {
    *error = why;
    return ERR_SENDING_DATA;
  }
  return 0;
}

}  // namespace

int RunTcpScopeOta(const std::string &bin_path, const std::string &lidar_ip,
                   const std::string &private_key_path,
                   const std::function<void(int, const std::string &)> &progress,
                   std::string *error, const TcpScopeOtaOptions &options) {
  init_crc32_tab();
  int last_bucket = -1;
  std::string last_stage;
  auto report = [&](int percent, const std::string &stage) {
    const int bucket = percent / 10;
    if (stage != last_stage || bucket != last_bucket) {
      last_stage = stage;
      last_bucket = bucket;
      UnifiedLog("TW_INFO", std::string("[OTA] ") + stage + " " +
                                std::to_string(percent) + "%");
    }
    if (progress) {
      progress(percent, stage);
    }
  };

  UnifiedLog("TW_INFO", std::string("[OTA] hash and sign ") + bin_path);
  unsigned char hash[SHA256_DIGEST_LENGTH];
  if (!Sha256File(bin_path, hash, error)) {
    return ERR_FILE_NO_FOUND;
  }
  std::vector<uint8_t> signature;
  if (!SignDigest(hash, private_key_path, &signature, error)) {
    return ERR_VALIDATION_FAILED;
  }
  if (signature.size() > 1024) {
    *error = "signature longer than frame payload";
    return ERR_VALIDATION_FAILED;
  }

  UnifiedLog("TW_INFO", std::string("[OTA] connect ") + lidar_ip + ":" +
                            std::to_string(kOtaPort));
  TcpConn tcp;
  if (!tcp.Connect(lidar_ip, kOtaPort, error)) {
    return ERR_OPEN_FAILED;
  }

  SendCmd cmd{};
  RecvCmd resp{};
  cmd.cmd_flags = 0xAA;

  // 与上位机一致：先发测试命令，不等待应答。
  cmd.package_cnt = 1;
  cmd.cmd_datalen = 2;
  cmd.cmd_type = kCmdTest;
  cmd.param_type = 0x34;
  if (!SendAndMaybeRecv(&tcp, &cmd, &resp, false, error)) {
    return ERR_START_TRANSMISSION;
  }

  cmd = SendCmd{};
  cmd.cmd_flags = 0xAA;
  cmd.package_cnt = 1;
  cmd.cmd_type = kCmdOta;
  cmd.param_type = 0x0;  // 进入 OTA
  if (!SendAndMaybeRecv(&tcp, &cmd, &resp, true, error)) {
    return ERR_SET_OTA_MODE_FAILED;
  }
  if (resp.exe_result != kExeOk) {
    *error = "lidar refused OTA mode";
    return ERR_SET_OTA_MODE_FAILED;
  }

  cmd = SendCmd{};
  cmd.cmd_flags = 0xAA;
  cmd.package_cnt = 2;
  cmd.package_squen = 0;
  cmd.cmd_datalen = static_cast<uint16_t>(signature.size());
  cmd.cmd_type = kCmdOta;
  cmd.param_type = kVisa;
  std::memcpy(cmd.param_data, signature.data(), signature.size());
  if (!SendAndMaybeRecv(&tcp, &cmd, &resp, true, error)) {
    return ERR_VALIDATION_FAILED;
  }

  cmd.package_squen = 1;
  cmd.cmd_datalen = SHA256_DIGEST_LENGTH;
  std::memset(cmd.param_data, 0, sizeof(cmd.param_data));
  std::memcpy(cmd.param_data, hash, SHA256_DIGEST_LENGTH);
  if (!SendAndMaybeRecv(&tcp, &cmd, &resp, true, error)) {
    return ERR_VALIDATION_FAILED;
  }
  // 上位机在摘要包之后再读一帧签证结果。
  if (!tcp.RecvAll(&resp, sizeof(resp), kIoTimeoutMs)) {
    *error = "visa result timeout";
    return ERR_VALIDATION_FAILED;
  }
  if (resp.exe_result == kVisaFail || resp.exe_result != kVisaOk) {
    *error = "visa rejected";
    return ERR_VALIDATION_FAILED;
  }
  UnifiedLog("TW_INFO", std::string("[OTA] visa accepted"));

  std::ifstream image(bin_path, std::ios::binary);
  if (!image) {
    *error = "failed to open firmware";
    return ERR_FILE_NO_FOUND;
  }
  image.seekg(0, std::ios::end);
  const auto file_size = static_cast<size_t>(image.tellg());
  image.seekg(0, std::ios::beg);
  uint8_t image_file_type = options.param_type;
  if (!options.fixed_param_type) {
    image.seekg(5);  // image_file_header_format_st::image_file_type
    image.read(reinterpret_cast<char *>(&image_file_type), 1);
    image.seekg(0, std::ios::beg);
  }

  cmd = SendCmd{};
  cmd.cmd_flags = 0xAA;
  cmd.cmd_type = kCmdOta;
  cmd.package_cnt = static_cast<uint16_t>(file_size / 1024 + 1);
  // 签证摘要包序号是 1，首包标识在上位机里再加 1。
  cmd.package_squen = 2;
  cmd.param_type = image_file_type;
  if (!SendAndMaybeRecv(&tcp, &cmd, &resp, true, error)) {
    return ERR_SENDING_DATA;
  }
  if (const int reply = FirmwareReplyError(resp, options.mcu_reply, "firmware header rejected", error)) {
    return reply;
  }

  AES_KEY aes;
  AES_set_encrypt_key(hash, 256, &aes);
  unsigned char iv[SHA256_DIGEST_LENGTH];
  std::memcpy(iv, hash, SHA256_DIGEST_LENGTH);

  report(0, "Sending file");
  size_t sent_blocks = 0;
  const size_t total_blocks = file_size / 1024 + (file_size % 1024 ? 1 : 0);
  while (image) {
    unsigned char plain[1024] = {};
    image.read(reinterpret_cast<char *>(plain), 1024);
    const auto n = static_cast<size_t>(image.gcount());
    if (n == 0) {
      break;
    }
    unsigned char cipher[1024];
    AES_cbc_encrypt(plain, cipher, 1024, &aes, iv, AES_ENCRYPT);
    std::memcpy(cmd.param_data, cipher, 1024);
    cmd.cmd_datalen = static_cast<uint16_t>(n);
    cmd.package_cnt++;
    cmd.package_squen++;
    if (!SendAndMaybeRecv(&tcp, &cmd, &resp, true, error)) {
      return ERR_SENDING_DATA;
    }
    if (const int reply = FirmwareReplyError(resp, options.mcu_reply, "firmware packet rejected", error)) {
      return reply;
    }
    ++sent_blocks;
    if (total_blocks > 0) {
      report(static_cast<int>(sent_blocks * 100 / total_blocks), "Sending file");
    }
  }

  cmd.cmd_type = kCmdEnd;
  if (!tcp.SendAll(&cmd, sizeof(cmd))) {
    *error = "failed to send end marker";
    return ERR_SENDING_DATA;
  }

  report(0, "Waiting for lidar");
  for (int attempt = 0; attempt < 2; ++attempt) {
    while (tcp.RecvAll(&resp, sizeof(resp), kFlashWaitMs)) {
      if (options.mcu_reply && resp.exe_result == kMcuFail) {
        *error = "MCU update rejected";
        return ERR_DEVICE_RESPONSE;
      }
      if (resp.param_type == kProgress) {
        const int percent = ProgressOf(resp.progress_marker);
        if (percent >= 0) {
          report(percent, "Flashing");
        }
        continue;
      }
      if (resp.param_type == kSuccess) {
        report(100, "Update complete");
        return UPDATE_SUCCESS;
      }
      if (resp.param_type == kFault) {
        *error = "lidar reported update failure";
        return ERR_DEVICE_RESPONSE;
      }
    }
  }
  *error = "lidar response timeout";
  return ERR_WAIT_ACK_TIMEOUT;
}

}  // namespace tanway
