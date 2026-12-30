#include "ILidarDevice.h"
#include "../../../public/OtaServer.h"

#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <openssl/sha.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace tanway {
namespace {

constexpr int kMaxLine = 8192;

void BoardVersions(const std::string &text, std::string *ps, std::string *pl) {
  ps->clear();
  pl->clear();
  size_t begin = 0;
  while (begin <= text.size()) {
    const size_t end = text.find('\n', begin);
    const size_t stop = end == std::string::npos ? text.size() : end;
    std::string line = text.substr(begin, stop - begin);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const size_t colon = line.find(':');
    if (colon != std::string::npos) {
      const std::string name = line.substr(0, colon);
      std::string value = line.substr(colon + 1);
      if (!value.empty() && value.front() == ' ') {
        value.erase(value.begin());
      }
      if (name == "psVersion" || name == "MainBoardVersion") {
        *ps = std::move(value);
      } else if (name == "plVersion" || name == "DataBoardVersion") {
        *pl = std::move(value);
      }
    }
    if (end == std::string::npos) {
      break;
    }
    begin = end + 1;
  }
}

std::string JsonEscape(const std::string &in) {
  std::string out;
  out.reserve(in.size() + 8);
  for (unsigned char c : in) {
    switch (c) {
    case '\\':
      out += "\\\\";
      break;
    case '"':
      out += "\\\"";
      break;
    case '\n':
      out += "\\n";
      break;
    case '\r':
      out += "\\r";
      break;
    case '\t':
      out += "\\t";
      break;
    default:
      if (c < 0x20) {
        char buf[8];
        std::snprintf(buf, sizeof(buf), "\\u%04x", c);
        out += buf;
      } else {
        out.push_back(static_cast<char>(c));
      }
      break;
    }
  }
  return out;
}

struct JsonValue {
  enum Type { kString, kNull, kOther };
  Type type = kOther;
  std::string text;
};

class JsonCursor {
public:
  explicit JsonCursor(const std::string &s) : s_(s) {}

  bool ParseObject(std::map<std::string, JsonValue> *out) {
    SkipWs();
    if (!Consume('{')) {
      return false;
    }
    SkipWs();
    if (Consume('}')) {
      return Finish();
    }
    while (pos_ < s_.size()) {
      SkipWs();
      std::string key;
      if (!ParseString(&key)) {
        return false;
      }
      SkipWs();
      if (!Consume(':')) {
        return false;
      }
      SkipWs();
      JsonValue value;
      if (!ParseValue(&value)) {
        return false;
      }
      (*out)[key] = std::move(value);
      SkipWs();
      if (Consume('}')) {
        return Finish();
      }
      if (!Consume(',')) {
        return false;
      }
    }
    return false;
  }

private:
  bool Finish() {
    SkipWs();
    return pos_ == s_.size();
  }

  void SkipWs() {
    while (pos_ < s_.size() &&
           std::isspace(static_cast<unsigned char>(s_[pos_]))) {
      ++pos_;
    }
  }

  bool Consume(char c) {
    if (pos_ < s_.size() && s_[pos_] == c) {
      ++pos_;
      return true;
    }
    return false;
  }

  bool ParseString(std::string *out) {
    if (!Consume('"')) {
      return false;
    }
    out->clear();
    while (pos_ < s_.size()) {
      const char c = s_[pos_++];
      if (c == '"') {
        return true;
      }
      if (c != '\\') {
        out->push_back(c);
        continue;
      }
      if (pos_ >= s_.size()) {
        return false;
      }
      const char e = s_[pos_++];
      switch (e) {
      case '"':
      case '\\':
      case '/':
        out->push_back(e);
        break;
      case 'b':
        out->push_back('\b');
        break;
      case 'f':
        out->push_back('\f');
        break;
      case 'n':
        out->push_back('\n');
        break;
      case 'r':
        out->push_back('\r');
        break;
      case 't':
        out->push_back('\t');
        break;
      case 'u':
        if (pos_ + 4 > s_.size()) {
          return false;
        }
        pos_ += 4;
        out->push_back('?');
        break;
      default:
        return false;
      }
    }
    return false;
  }

  bool ParseValue(JsonValue *out) {
    if (pos_ >= s_.size()) {
      return false;
    }
    if (s_[pos_] == '"') {
      out->type = JsonValue::kString;
      return ParseString(&out->text);
    }
    if (s_.compare(pos_, 4, "null") == 0) {
      pos_ += 4;
      out->type = JsonValue::kNull;
      return true;
    }
    if (s_[pos_] == '{' || s_[pos_] == '[') {
      return SkipContainer();
    }
    if (s_.compare(pos_, 4, "true") == 0) {
      pos_ += 4;
      out->type = JsonValue::kOther;
      return true;
    }
    if (s_.compare(pos_, 5, "false") == 0) {
      pos_ += 5;
      out->type = JsonValue::kOther;
      return true;
    }
    if (s_[pos_] == '-' || std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
      if (s_[pos_] == '-') {
        ++pos_;
      }
      if (pos_ >= s_.size() ||
          !std::isdigit(static_cast<unsigned char>(s_[pos_]))) {
        return false;
      }
      while (pos_ < s_.size() &&
             (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
              s_[pos_] == '.' || s_[pos_] == 'e' || s_[pos_] == 'E' ||
              s_[pos_] == '+' || s_[pos_] == '-')) {
        ++pos_;
      }
      out->type = JsonValue::kOther;
      return true;
    }
    return false;
  }

  bool SkipContainer() {
    const char open = s_[pos_++];
    const char close = open == '{' ? '}' : ']';
    int depth = 1;
    bool in_string = false;
    bool escape = false;
    while (pos_ < s_.size() && depth > 0) {
      const char c = s_[pos_++];
      if (in_string) {
        if (escape) {
          escape = false;
        } else if (c == '\\') {
          escape = true;
        } else if (c == '"') {
          in_string = false;
        }
        continue;
      }
      if (c == '"') {
        in_string = true;
      } else if (c == open) {
        ++depth;
      } else if (c == close) {
        --depth;
      }
    }
    return depth == 0;
  }

  const std::string &s_;
  size_t pos_ = 0;
};

bool ParseRequest(const std::string &line,
                  std::map<std::string, JsonValue> *fields) {
  JsonCursor cursor(line);
  return cursor.ParseObject(fields);
}

const JsonValue *Find(const std::map<std::string, JsonValue> &fields,
                      const char *key) {
  const auto it = fields.find(key);
  if (it == fields.end()) {
    return nullptr;
  }
  return &it->second;
}

bool IsLowerSha256(const std::string &s) {
  if (s.size() != 64) {
    return false;
  }
  for (unsigned char c : s) {
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) {
      return false;
    }
  }
  return true;
}

#ifndef _WIN32
bool Sha256File(const std::string &path, std::string *hex) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return false;
  }
  SHA256_CTX ctx;
  SHA256_Init(&ctx);
  char buf[8192];
  while (in) {
    in.read(buf, sizeof(buf));
    if (in.gcount() > 0) {
      SHA256_Update(&ctx, buf, static_cast<size_t>(in.gcount()));
    }
  }
  if (in.bad()) {
    return false;
  }
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256_Final(hash, &ctx);
  static const char *kHex = "0123456789abcdef";
  hex->assign(64, '0');
  for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
    (*hex)[i * 2] = kHex[hash[i] >> 4];
    (*hex)[i * 2 + 1] = kHex[hash[i] & 0x0f];
  }
  return true;
}

bool RegularReadableFile(const std::string &path) {
  struct stat st;
  if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) {
    return false;
  }
  return access(path.c_str(), R_OK) == 0;
}

bool SendAll(int fd, const char *data, size_t n) {
  while (n > 0) {
    const ssize_t w = ::send(fd, data, n, MSG_NOSIGNAL);
    if (w < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    data += w;
    n -= static_cast<size_t>(w);
  }
  return true;
}
#endif

std::string StatusLine(const std::string &status, int progress, int result) {
  return std::string("{\"cmd\":\"status\",\"status\":\"") + JsonEscape(status) +
         "\",\"progress\":" + std::to_string(progress) +
         ",\"result\":" + std::to_string(result) + "}";
}

}  // namespace

struct OtaServer::Impl {
  explicit Impl(ILidarDevice &device) : device(device) {}

  ILidarDevice &device;
  std::mutex state_mu;
  std::mutex io_mu;
  bool has_task = false;
  int result = 0;
  std::string status_text;
  int progress = 0;
  bool last_sent_valid = false;
  std::string last_status;
  int last_progress = 0;
  int last_result = 0;

  std::atomic<bool> running{false};
  std::atomic<int> inflight{0};
  int listen_fd = -1;
  int client_fd = -1;
  std::thread accept_thread;
  std::thread upgrade_thread;

  bool Busy() {
    std::lock_guard<std::mutex> lock(state_mu);
    return has_task && result == UPDATE_IN_PROGRESS;
  }

  void Publish() {
    std::string line;
    int fd = -1;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (!has_task) {
        return;
      }
      if (last_sent_valid && last_status == status_text &&
          last_progress == progress && last_result == result) {
        return;
      }
      last_sent_valid = true;
      last_status = status_text;
      last_progress = progress;
      last_result = result;
      line = StatusLine(status_text, progress, result);
    }
    std::lock_guard<std::mutex> io(io_mu);
    fd = client_fd;
    if (fd < 0) {
      return;
    }
#ifndef _WIN32
    if (!SendAll(fd, line.data(), line.size()) || !SendAll(fd, "\n", 1)) {
      ::shutdown(fd, SHUT_RDWR);
    }
#else
    (void)fd;
#endif
  }

  void NoteStatus(int code) {
    inflight.fetch_add(1);
    struct Guard {
      std::atomic<int> *counter;
      ~Guard() { counter->fetch_sub(1); }
    } guard{&inflight};
    if (!running.load()) {
      return;
    }
    const int progress_now = device.GetUpdateProgress();
    std::string status_now = device.GetUpdateStatus();
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (!running.load()) {
        return;
      }
      has_task = true;
      result = code;
      progress = progress_now;
      if (!status_now.empty()) {
        status_text = std::move(status_now);
      }
    }
    Publish();
  }

  void RefreshProgress() {
    bool active = false;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      active = running.load() && has_task && result == UPDATE_IN_PROGRESS;
    }
    if (!active) {
      return;
    }
    const int progress_now = device.GetUpdateProgress();
    std::string status_now = device.GetUpdateStatus();
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (!(has_task && result == UPDATE_IN_PROGRESS)) {
        return;
      }
      progress = progress_now;
      if (!status_now.empty()) {
        status_text = std::move(status_now);
      }
    }
    Publish();
  }

  void RunUpgrade(std::string path) {
    const int progress_now = device.GetUpdateProgress();
    std::string status_now = device.GetUpdateStatus();
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (result == UPDATE_IN_PROGRESS) {
        progress = progress_now;
        if (!status_now.empty()) {
          status_text = std::move(status_now);
        }
      }
    }
    Publish();

    int code = ERR_OPEN_FAILED;
    try {
      code = device.StartUpdateLidarPackage(path);
    } catch (...) {
      code = ERR_OPEN_FAILED;
    }
    if (code < 0) {
      const int failed_progress = device.GetUpdateProgress();
      std::string failed_status = device.GetUpdateStatus();
      {
        std::lock_guard<std::mutex> lock(state_mu);
        has_task = true;
        result = code;
        progress = failed_progress;
        if (!failed_status.empty()) {
          status_text = std::move(failed_status);
        }
      }
      Publish();
    }
  }

#ifndef _WIN32
  bool WriteLine(const std::string &line) {
    std::lock_guard<std::mutex> io(io_mu);
    if (client_fd < 0) {
      return false;
    }
    return SendAll(client_fd, line.data(), line.size()) &&
           SendAll(client_fd, "\n", 1);
  }

  void CloseClient() {
    std::lock_guard<std::mutex> io(io_mu);
    if (client_fd >= 0) {
      ::close(client_fd);
      client_fd = -1;
    }
  }

  void HandleLine(std::string line) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (line.empty()) {
      return;
    }
    std::map<std::string, JsonValue> fields;
    if (!ParseRequest(line, &fields)) {
      WriteLine("{\"cmd\":\"error\",\"code\":-1,\"message\":\"invalid json\"}");
      return;
    }
    const JsonValue *cmd = Find(fields, "cmd");
    if (cmd == nullptr || cmd->type != JsonValue::kString) {
      WriteLine("{\"cmd\":\"error\",\"code\":-1,\"message\":\"invalid json\"}");
      return;
    }
    if (cmd->text == "query_version") {
      std::string ps;
      std::string pl; 
      BoardVersions(device.QueryBoardVersion(), &ps, &pl);
      WriteLine(std::string("{\"cmd\":\"query_version\",\"ps_version\":\"") +
                JsonEscape(ps) + "\",\"pl_version\":\"" + JsonEscape(pl) +
                "\"}");
      return;
    }
    if (cmd->text == "query_status") {
      bool has = false;
      int code = 0;
      int percent = 0;
      std::string status;
      {
        std::lock_guard<std::mutex> lock(state_mu);
        has = has_task;
        code = result;
        percent = progress;
        status = status_text;
      }
      if (!has) {
        WriteLine(
            "{\"cmd\":\"query_status\",\"status\":\"Idle\",\"progress\":0,"
            "\"result\":null}");
        return;
      }
      WriteLine(std::string("{\"cmd\":\"query_status\",\"status\":\"") +
                JsonEscape(status) + "\",\"progress\":" +
                std::to_string(percent) + ",\"result\":" +
                std::to_string(code) + "}");
      return;
    }
    if (cmd->text == "start_upgrade") {
      const JsonValue *path = Find(fields, "path");
      const JsonValue *sha = Find(fields, "sha256");
      if (path == nullptr || sha == nullptr ||
          path->type != JsonValue::kString || sha->type != JsonValue::kString) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":-1,\"message\":\"missing "
            "field\"}");
        return;
      }
      if (!IsLowerSha256(sha->text)) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":-1,\"message\":\"invalid "
            "sha256\"}");
        return;
      }
      if (Busy()) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":1,\"message\":\"upgrade in "
            "progress\"}");
        return;
      }
      if (!RegularReadableFile(path->text)) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":-1,\"message\":\"file not "
            "found\"}");
        return;
      }
      std::string actual;
      if (!Sha256File(path->text, &actual)) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":-1,\"message\":\"file not "
            "found\"}");
        return;
      }
      if (actual != sha->text) {
        WriteLine(
            "{\"cmd\":\"start_upgrade\",\"code\":-1,\"message\":\"sha256 "
            "mismatch\"}");
        return;
      }
      if (upgrade_thread.joinable()) {
        upgrade_thread.join();
      }
      {
        std::lock_guard<std::mutex> lock(state_mu);
        has_task = true;
        result = UPDATE_IN_PROGRESS;
        progress = 0;
        status_text = "Idle";
        last_sent_valid = false;
      }
      if (!WriteLine("{\"cmd\":\"start_upgrade\",\"code\":0}")) {
        std::lock_guard<std::mutex> lock(state_mu);
        has_task = false;
        result = 0;
        return;
      }
      upgrade_thread = std::thread([this, path = path->text] {
        RunUpgrade(path);
      });
      return;
    }
    WriteLine("{\"cmd\":\"error\",\"code\":-1,\"message\":\"invalid json\"}");
  }

  void Loop() {
    std::string pending;
    bool dropping = false;
    while (running.load()) {
      pollfd pfds[2];
      int nfd = 0;
      pfds[nfd].fd = listen_fd;
      pfds[nfd].events = POLLIN;
      ++nfd;
      int watched_client = -1;
      {
        std::lock_guard<std::mutex> io(io_mu);
        watched_client = client_fd;
      }
      if (watched_client >= 0) {
        pfds[nfd].fd = watched_client;
        pfds[nfd].events = POLLIN;
        ++nfd;
      }
      const int rc = ::poll(pfds, static_cast<nfds_t>(nfd), 200);
      if (!running.load()) {
        break;
      }
      if (rc < 0) {
        if (errno == EINTR) {
          continue;
        }
        break;
      }
      if (rc == 0) {
        RefreshProgress();
        continue;
      }
      for (int i = 0; i < nfd; ++i) {
        if ((pfds[i].revents & POLLIN) == 0) {
          continue;
        }
        if (pfds[i].fd == listen_fd) {
          const int fd = ::accept(listen_fd, nullptr, nullptr);
          if (fd < 0) {
            continue;
          }
          std::lock_guard<std::mutex> io(io_mu);
          if (client_fd >= 0) {
            ::close(fd);
          } else {
            client_fd = fd;
            pending.clear();
            dropping = false;
          }
          continue;
        }
        char buf[1024];
        const ssize_t n = ::recv(pfds[i].fd, buf, sizeof(buf), 0);
        if (n <= 0) {
          CloseClient();
          pending.clear();
          dropping = false;
          continue;
        }
        for (ssize_t k = 0; k < n; ++k) {
          const char c = buf[k];
          if (c == '\n') {
            if (dropping) {
              dropping = false;
              pending.clear();
              continue;
            }
            HandleLine(std::move(pending));
            pending.clear();
            continue;
          }
          if (dropping) {
            continue;
          }
          pending.push_back(c);
          if (pending.size() >= static_cast<size_t>(kMaxLine)) {
            dropping = true;
            pending.clear();
            WriteLine(
                "{\"cmd\":\"error\",\"code\":-1,\"message\":\"invalid json\"}");
          }
        }
      }
      RefreshProgress();
    }
  }
#endif
};

OtaServer::OtaServer(ILidarDevice &device) : impl_(new Impl(device)) {}

OtaServer::~OtaServer() {
  Stop();
  delete impl_;
  impl_ = nullptr;
}

bool OtaServer::Start(const std::string &ip, uint16_t port) {
#ifdef _WIN32
  (void)ip;
  (void)port;
  return false;
#else
  if (impl_->running.load()) {
    return false;
  }
  const std::string bind_ip = ip.empty() ? "127.0.0.1" : ip;
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    return false;
  }
  int yes = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, bind_ip.c_str(), &addr.sin_addr) != 1) {
    ::close(fd);
    return false;
  }
  if (::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 ||
      ::listen(fd, 4) != 0) {
    ::close(fd);
    return false;
  }
  impl_->listen_fd = fd;
  impl_->running.store(true);
  impl_->device.SetUpdateCallback([this](FirmwareUpdateStatus status) {
    impl_->NoteStatus(static_cast<int>(status));
  });
  impl_->accept_thread = std::thread([this] { impl_->Loop(); });
  return true;
#endif
}

void OtaServer::Stop() {
  if (impl_ == nullptr) {
    return;
  }
  impl_->running.store(false);
#ifndef _WIN32
  {
    std::lock_guard<std::mutex> io(impl_->io_mu);
    if (impl_->listen_fd >= 0) {
      ::shutdown(impl_->listen_fd, SHUT_RDWR);
    }
    if (impl_->client_fd >= 0) {
      ::shutdown(impl_->client_fd, SHUT_RDWR);
    }
  }
#endif
  if (impl_->accept_thread.joinable()) {
    impl_->accept_thread.join();
  }
  impl_->device.SetUpdateCallback({});
  while (impl_->inflight.load() > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (impl_->upgrade_thread.joinable()) {
    impl_->upgrade_thread.join();
  }
#ifndef _WIN32
  std::lock_guard<std::mutex> io(impl_->io_mu);
  if (impl_->client_fd >= 0) {
    ::close(impl_->client_fd);
    impl_->client_fd = -1;
  }
  if (impl_->listen_fd >= 0) {
    ::close(impl_->listen_fd);
    impl_->listen_fd = -1;
  }
#endif
}

}  // namespace tanway
