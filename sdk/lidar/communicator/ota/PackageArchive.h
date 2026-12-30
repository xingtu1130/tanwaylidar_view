#pragma once

#include <string>

namespace tanway {

// 解开 tar.gz，包内若还有 tar.gz 会继续解。只收集扩展名正好是 .bin 的文件，
// .bin.md5 不计入。extract_dir 为空时，临时目录建在压缩包旁边；指定时建在该目录下。
// 临时目录都在析构时删除，不改动指定目录里原有的文件。
class PackageArchive {
public:
  PackageArchive() = default;
  ~PackageArchive();

  PackageArchive(const PackageArchive &) = delete;
  PackageArchive &operator=(const PackageArchive &) = delete;

  // 解压一次。之后可对同一结果多次 FindBin，对象析构前路径一直有效。
  bool Extract(const std::string &archive_path, std::string *error,
               const std::string &extract_dir = "");

  // name_token 为大小写不敏感子串，例如 "PS_V7.2"、"MCU"。
  // 没有匹配时 *bin_path 为空且返回 true。多个匹配按文件名版本号取最新，
  // 没有版本号时用修改时间。
  bool FindBin(const std::string &name_token, std::string *bin_path,
               std::string *error) const;

  // 解压并选出一个。没有匹配返回 false。
  bool ExtractAndPick(const std::string &archive_path,
                      const std::string &name_token, std::string *error,
                      const std::string &extract_dir = "");

  const std::string &bin_path() const { return bin_path_; }

private:
  std::string root_;
  std::string bin_path_;
};

}  // namespace tanway
