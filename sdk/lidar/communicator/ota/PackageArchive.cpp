#include "PackageArchive.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace tanway {
namespace {

namespace fs = std::filesystem;

std::string ToLower(std::string s) {
  for (char &ch : s) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return s;
}

// 从文件名里取 Vx.y.z。优先读 token 后面的版本（PS_V7.2.3 / FPGA_V1.2.3）。
bool ParseVersion(const std::string &lower_name, int *a, int *b, int *c) {
  const std::string tags[] = {"ps_v", "fpga_v", "_v"};
  for (const std::string &tag : tags) {
    const auto pos = lower_name.find(tag);
    if (pos == std::string::npos) {
      continue;
    }
    int va = 0, vb = 0, vc = 0;
    if (std::sscanf(lower_name.c_str() + pos + tag.size(), "%d.%d.%d", &va, &vb,
                    &vc) == 3) {
      *a = va;
      *b = vb;
      *c = vc;
      return true;
    }
  }
  return false;
}

struct Candidate {
  fs::path path;
  bool has_version = false;
  int a = 0;
  int b = 0;
  int c = 0;
  fs::file_time_type mtime{};
};

bool Newer(const Candidate &lhs, const Candidate &rhs) {
  if (lhs.has_version != rhs.has_version) {
    return lhs.has_version;
  }
  if (lhs.has_version) {
    if (lhs.a != rhs.a) {
      return lhs.a > rhs.a;
    }
    if (lhs.b != rhs.b) {
      return lhs.b > rhs.b;
    }
    if (lhs.c != rhs.c) {
      return lhs.c > rhs.c;
    }
  }
  return lhs.mtime > rhs.mtime;
}

bool EndsWith(const std::string &lower, const char *suffix) {
  const std::size_t n = std::strlen(suffix);
  return lower.size() >= n && lower.compare(lower.size() - n, n, suffix) == 0;
}

bool IsTarGz(const std::string &lower_name) {
  return EndsWith(lower_name, ".tar.gz") || EndsWith(lower_name, ".tgz");
}

bool IsBin(const std::string &lower_name) { return EndsWith(lower_name, ".bin"); }

void SilenceStderr() {
  const int devnull = open("/dev/null", O_WRONLY);
  if (devnull >= 0) {
    dup2(devnull, STDERR_FILENO);
    close(devnull);
  }
}

bool ChildExited(pid_t pid, int *code) {
  int status = 0;
  if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status)) {
    return false;
  }
  *code = WEXITSTATUS(status);
  return true;
}

// gzip 管道交给 tar。新固件包解完后常带 trailing garbage，gzip 因此返回 2，
// tar 仍能读完整个归档；这种警告在 tar 成功时视为解压成功。
bool RunTar(const std::string &archive, const std::string &dest, std::string *error) {
  int pipefd[2] = {-1, -1};
  if (pipe(pipefd) != 0) {
    *error = "failed to extract tar.gz (could not create pipe)";
    return false;
  }

  const pid_t gzip_pid = fork();
  if (gzip_pid < 0) {
    close(pipefd[0]);
    close(pipefd[1]);
    *error = "failed to start gzip";
    return false;
  }
  if (gzip_pid == 0) {
    dup2(pipefd[1], STDOUT_FILENO);
    close(pipefd[0]);
    close(pipefd[1]);
    SilenceStderr();
    execlp("gzip", "gzip", "-dc", archive.c_str(), static_cast<char *>(nullptr));
    _exit(127);
  }

  const pid_t tar_pid = fork();
  if (tar_pid < 0) {
    close(pipefd[0]);
    close(pipefd[1]);
    int unused = 0;
    ChildExited(gzip_pid, &unused);
    *error = "failed to start tar";
    return false;
  }
  if (tar_pid == 0) {
    dup2(pipefd[0], STDIN_FILENO);
    close(pipefd[0]);
    close(pipefd[1]);
    SilenceStderr();
    execlp("tar", "tar", "-xf", "-", "-C", dest.c_str(),
           static_cast<char *>(nullptr));
    _exit(127);
  }

  close(pipefd[0]);
  close(pipefd[1]);

  int tar_code = -1;
  int gzip_code = -1;
  const bool tar_ok = ChildExited(tar_pid, &tar_code);
  const bool gzip_ok = ChildExited(gzip_pid, &gzip_code);
  // gzip 0 正常，2 是警告（trailing garbage）。tar 必须完整读完。
  if (!tar_ok || tar_code != 0 || !gzip_ok || (gzip_code != 0 && gzip_code != 2)) {
    *error = "failed to extract tar.gz (tar/gzip missing or archive invalid)";
    return false;
  }
  return true;
}

std::string UnpackDirName(const fs::path &archive) {
  std::string name = archive.filename().string();
  const std::string lower = ToLower(name);
  if (EndsWith(lower, ".tar.gz")) {
    name.resize(name.size() - 7);
  } else if (EndsWith(lower, ".tgz")) {
    name.resize(name.size() - 4);
  }
  return name + "_unpacked";
}

// 外层解开后，把目录里出现的 tar.gz / tgz 继续解开，直到没有新的压缩包。
bool ExtractNestedArchives(const fs::path &root, std::string *error) {
  std::vector<std::string> done;
  for (int round = 0; round < 8; ++round) {
    std::vector<fs::path> pending;
    std::error_code ec;
    for (const auto &entry : fs::recursive_directory_iterator(root, ec)) {
      if (ec || !entry.is_regular_file()) {
        continue;
      }
      const std::string lower = ToLower(entry.path().filename().string());
      if (!IsTarGz(lower)) {
        continue;
      }
      const std::string key = entry.path().string();
      if (std::find(done.begin(), done.end(), key) != done.end()) {
        continue;
      }
      pending.push_back(entry.path());
    }
    if (pending.empty()) {
      return true;
    }
    for (const fs::path &archive : pending) {
      done.push_back(archive.string());
      fs::path dest = archive.parent_path() / UnpackDirName(archive);
      for (int n = 2; fs::exists(dest); ++n) {
        dest = archive.parent_path() /
               (UnpackDirName(archive) + "_" + std::to_string(n));
      }
      std::error_code mkdir_ec;
      if (!fs::create_directory(dest, mkdir_ec)) {
        *error = "failed to create directory for " + archive.filename().string();
        return false;
      }
      if (!RunTar(archive.string(), dest.string(), error)) {
        return false;
      }
    }
  }
  *error = "firmware package nesting is too deep";
  return false;
}

// 各层解压结果里的 BIN 收到同一目录，后续仍按文件名匹配。
bool CollectBins(const fs::path &root, std::string *error) {
  const fs::path bin_dir = root / "firmware_bins";
  std::error_code ec;
  if (fs::exists(bin_dir, ec)) {
    if (!fs::is_directory(bin_dir, ec)) {
      *error = "firmware bin path is not a directory";
      return false;
    }
  } else if (!fs::create_directory(bin_dir, ec)) {
    *error = "failed to create firmware bin directory";
    return false;
  }

  std::vector<fs::path> bins;
  const std::string prefix = bin_dir.string() + "/";
  for (const auto &entry : fs::recursive_directory_iterator(root, ec)) {
    if (ec || !entry.is_regular_file()) {
      continue;
    }
    const std::string path = entry.path().string();
    if (path.compare(0, prefix.size(), prefix) == 0) {
      continue;
    }
    if (!IsBin(ToLower(entry.path().filename().string()))) {
      continue;
    }
    bins.push_back(entry.path());
  }

  for (const fs::path &src : bins) {
    fs::path dest = bin_dir / src.filename();
    for (int n = 2; fs::exists(dest); ++n) {
      dest = bin_dir / (src.stem().string() + "_" + std::to_string(n) +
                        src.extension().string());
    }
    std::error_code rename_ec;
    fs::rename(src, dest, rename_ec);
    if (rename_ec) {
      *error = "failed to move firmware " + src.filename().string();
      return false;
    }
  }
  return true;
}

}  // namespace

PackageArchive::~PackageArchive() {
  if (!root_.empty()) {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }
}

bool PackageArchive::Extract(const std::string &archive_path, std::string *error,
                             const std::string &extract_dir) {
  bin_path_.clear();
  if (!root_.empty()) {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }
  root_.clear();
  if (!fs::is_regular_file(archive_path)) {
    *error = "upgrade package not found: " + archive_path;
    return false;
  }

  fs::path parent;
  if (!extract_dir.empty()) {
    std::error_code ec;
    fs::create_directories(extract_dir, ec);
    if (ec || !fs::is_directory(extract_dir)) {
      *error = "failed to create extract directory " + extract_dir;
      return false;
    }
    parent = extract_dir;
  } else {
    parent = fs::path(archive_path).parent_path();
    if (parent.empty()) {
      parent = ".";
    }
  }
  // 只删除这个临时子目录，不碰指定目录里原有的文件。
  const std::string pattern = (parent / "tanway_scope_ota_XXXXXX").string();
  std::vector<char> tmpl(pattern.begin(), pattern.end());
  tmpl.push_back('\0');
  char *dir = mkdtemp(tmpl.data());
  if (!dir) {
    *error = "failed to create temp directory in " + parent.string();
    return false;
  }
  root_ = dir;

  if (!RunTar(archive_path, root_, error)) {
    return false;
  }
  if (!ExtractNestedArchives(root_, error)) {
    return false;
  }
  return CollectBins(root_, error);
}

bool PackageArchive::FindBin(const std::string &name_token, std::string *bin_path,
                             std::string *error) const {
  bin_path->clear();
  if (root_.empty()) {
    *error = "firmware package is not extracted";
    return false;
  }

  const std::string token = ToLower(name_token);
  std::vector<Candidate> matches;
  std::error_code ec;
  for (const auto &entry : fs::recursive_directory_iterator(root_, ec)) {
    if (ec || !entry.is_regular_file()) {
      continue;
    }
    const std::string name = entry.path().filename().string();
    const std::string lower = ToLower(name);
    // 只认以 .bin 结尾的文件。.bin.md5 含有 ".bin" 但不是固件。
    if (!IsBin(lower) || lower.find(token) == std::string::npos) {
      continue;
    }
    Candidate item;
    item.path = entry.path();
    item.has_version = ParseVersion(lower, &item.a, &item.b, &item.c);
    item.mtime = entry.last_write_time(ec);
    matches.push_back(item);
  }
  if (ec) {
    *error = "failed to scan extracted firmware";
    return false;
  }
  if (matches.empty()) {
    return true;
  }

  const auto best = std::max_element(matches.begin(), matches.end(),
                                     [](const Candidate &a, const Candidate &b) {
                                       return Newer(b, a);
                                     });
  *bin_path = best->path.string();
  return true;
}

bool PackageArchive::ExtractAndPick(const std::string &archive_path,
                                    const std::string &name_token,
                                    std::string *error,
                                    const std::string &extract_dir) {
  bin_path_.clear();
  if (!Extract(archive_path, error, extract_dir)) {
    return false;
  }
  if (!FindBin(name_token, &bin_path_, error)) {
    return false;
  }
  if (bin_path_.empty()) {
    *error = "no firmware in package matched \"" + name_token + "\"";
    return false;
  }
  return true;
}

}  // namespace tanway
