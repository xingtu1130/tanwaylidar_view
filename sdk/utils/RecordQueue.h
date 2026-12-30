#pragma once
#include "PackageList.h"
#include <atomic>

namespace tanway {
// 该类实现一个线程安全队列，用于存放网络部分接收到的udp包，当需要写入二进制文件时，从该队列中获取udp并写入
template <typename T>
class RecordQueue {
private:
  std::queue<T> m_queue;
  std::mutex m_mutex;
  std::atomic<bool> m_running{true};

public:
  RecordQueue() = default;
  ~RecordQueue() {};
  // 线程安全的向队列中存放network中接收到的数据
  void PushRecordPackage(T udpPackage) {
    // if(!m_running.load(std::memory_order_acquire))
    // //memory_order_acquire保证后续操作不重排到前面，性能优于 seq_cst
    //     return;
    std::lock_guard<std::mutex> lock(m_mutex);
    m_queue.push(std::move(udpPackage));
  }
  // 攒够一定数量的udp包后，统一拷贝到vector中
  bool TryDequeuePackage(std::vector<T> &udpPackages, size_t maxCount) {
    // if(!m_running.load(std::memory_order_acquire))
    //     return false;

    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_queue.empty())
      return false;
    size_t count = 0;
    while (!m_queue.empty() && count < maxCount) {
      udpPackages.push_back(std::move(m_queue.front()));
      m_queue.pop();
      count++;
    }
    return count > 0;
  }
  void Clear() {
    std::lock_guard<std::mutex> lock(m_mutex);
    while (!m_queue.empty()) {
      m_queue.pop();
    }
  }
};

} // namespace tanway
