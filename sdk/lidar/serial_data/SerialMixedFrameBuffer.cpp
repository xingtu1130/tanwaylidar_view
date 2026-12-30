#include "SerialMixedFrameBuffer.h"

#include <algorithm>
#include <cassert>
#include <cstring>

namespace tanway {

// 使用 16 位无符号差值比较循环帧号，相等不算更早；比较范围须小于半圈。
bool SerialMixedFrameBuffer::IsFrameBefore(uint16_t older, uint16_t newer) {
  if (older == newer) {
    return false;
  }
  return static_cast<uint16_t>(newer - older) < 0x8000U;
}

// 构造时预分配 16 个帧缓冲，每帧预留配置指定数量的包槽位。
SerialMixedFrameBuffer::SerialMixedFrameBuffer(
    SerialMixedFrameBufferConfig config)
    : config_(config) {
  // buf：依次处理的帧缓冲引用。
  for (auto &buf : buffers_) {
    buf.slots.resize(config_.packetsPerFrame);
  }
}

// 更新配置并丢弃旧帧及旧进度；调用方必须确保旧视图已停止使用。
void SerialMixedFrameBuffer::Configure(SerialMixedFrameBufferConfig config) {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  config_ = config;
  // progress：各路进度记录；重置后须重新观察该路数据。
  for (auto &progress : port_progress_) progress = PortProgress{};
  has_taken_frame_ = false;
  cv_.notify_all();
  // buf：依次处理的帧缓冲引用。
  for (auto &buf : buffers_) {
    buf.slots.assign(config_.packetsPerFrame, Slot{});
    buf.filled_count = 0;
    buf.complete = false;
    buf.max_in_frame_pkg = 0;
    buf.state = BufferState::Idle;
  }
}

// 持锁替换残帧通知，避免与接收/超时封帧并发访问同一回调对象。
void SerialMixedFrameBuffer::SetIncompleteFrameHandler(
    IncompleteFrameHandler fn) {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  on_incomplete_ = std::move(fn);
}

// 持锁替换背压通知；真正通知时会先复制回调，再到锁外执行。
void SerialMixedFrameBuffer::SetPushRejectedHandler(PushRejectedHandler fn) {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  on_push_rejected_ = std::move(fn);
}

// 设置停止等待标记并通知等待线程；若有 Ready 帧，取帧逻辑仍优先交付。
void SerialMixedFrameBuffer::AbortReadyWait() {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  abort_ready_wait_.store(true, std::memory_order_release);
  cv_.notify_all();
}

// 开始新一轮接收前清空帧和进度，恢复等待能力；配置及回调不变。
void SerialMixedFrameBuffer::Reset() {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  abort_ready_wait_.store(false, std::memory_order_release);
  // progress：各路进度记录；重置后须重新观察该路数据。
  for (auto &progress : port_progress_) progress = PortProgress{};
  has_taken_frame_ = false;
  // buf：依次处理的帧缓冲引用。
  for (auto &buf : buffers_) {
    // slot：该帧中按包号排列的单包槽位。
    for (auto &slot : buf.slots) {
      slot = Slot{};
    }
    buf.state = BufferState::Idle;
    buf.frame_no = 0;
    buf.filled_count = 0;
    buf.complete = false;
    buf.max_in_frame_pkg = 0;
  }
  push_reject_count_.store(0);
  cv_.notify_all();
}

// 保证帧槽位数量匹配配置；重新分配会丢弃原有槽位内容。
void SerialMixedFrameBuffer::EnsureSlotCapacityLocked(FrameBuffer &buf) {
  if (buf.slots.size() != config_.packetsPerFrame) {
    buf.slots.assign(config_.packetsPerFrame, Slot{});
    buf.filled_count = 0;
    buf.max_in_frame_pkg = 0;
  }
}

// 寻找可复用缓冲；Ready 和 Decoding 都不能被接收线程抢占。
int SerialMixedFrameBuffer::FindIdleBufferLocked() const {
  // i：帧缓冲数组下标，与协议帧号不是同一个概念。
  for (int i = 0; i < kBufferCount; ++i) {
    if (buffers_[i].state == BufferState::Idle) {
      return i;
    }
  }
  return -1;
}

// 只查找仍可写入的同帧缓冲，已封帧的数据不允许追加。
int SerialMixedFrameBuffer::FindBufferForFrameLocked(uint16_t frame_no) const {
  // i：帧缓冲数组下标，与协议帧号不是同一个概念。
  for (int i = 0; i < kBufferCount; ++i) {
    // buf：本轮扫描中的只读帧缓冲。
    const auto &buf = buffers_[i];
    if (buf.state == BufferState::Assembling &&
        buf.frame_no == frame_no) {
      return i;
    }
  }
  return -1;
}

// 复用空闲缓冲并清除上一帧内容，初始化新帧的空闲截止时间。
void SerialMixedFrameBuffer::BeginAssemblingLocked(int index,
                                                   uint16_t frame_no) {
  // buf：本次操作指定的帧缓冲，可修改状态或槽位。
  auto &buf = buffers_[index];
  EnsureSlotCapacityLocked(buf);
  // slot：逐个清空的原始包槽位。
  for (auto &slot : buf.slots) {
    slot = Slot{};
  }
  buf.frame_no = frame_no;
  buf.filled_count = 0;
  buf.complete = false;
  buf.max_in_frame_pkg = 0;
  buf.state = BufferState::Assembling;
  // now：单调时钟时间，不受系统授时或时区变化影响。
  const auto now = std::chrono::steady_clock::now();
  buf.last_packet_at = now;
  cv_.notify_all(); // 新建组装帧后唤醒原本无限等待的解算线程，由首包写入后再给出截止时间。
}

// 帧率已知时按最大包号计算剩余时间；否则沿用最后一次新包后的 105ms。
std::chrono::microseconds
SerialMixedFrameBuffer::IdleTimeoutLocked(uint16_t in_frame_pkg) const {
  const auto fallback =
      std::chrono::duration_cast<std::chrono::microseconds>(frame_idle_timeout_);
  if (config_.frameRateHz <= 0 || config_.packetsPerFrame == 0 ||
      in_frame_pkg == 0 || in_frame_pkg > config_.packetsPerFrame) {
    return fallback;
  }
  const uint32_t remaining = config_.packetsPerFrame - in_frame_pkg;
  const uint64_t frame_period_us =
      1000000ull / static_cast<uint32_t>(config_.frameRateHz);
  const uint64_t margin_us = config_.frameTimeoutMarginUs > 0
                                 ? static_cast<uint64_t>(config_.frameTimeoutMarginUs)
                                 : 0;
  const uint64_t timeout_us =
      static_cast<uint64_t>(remaining) * frame_period_us / config_.packetsPerFrame +
      margin_us;
  return std::chrono::microseconds(timeout_us);
}

// 只有已收到包的组装帧参与空闲超时，其他状态返回最大时间以排除定时唤醒。
std::chrono::steady_clock::time_point
SerialMixedFrameBuffer::SealDeadlineLocked(int index) const {
  // buf：只读访问指定帧的计时和状态。
  const auto &buf = buffers_[index];
  if (buf.state != BufferState::Assembling || buf.max_in_frame_pkg == 0) {
    return std::chrono::steady_clock::time_point::max();
  }
  return buf.last_packet_at + IdleTimeoutLocked(buf.max_in_frame_pkg);
}

// 使用本轮统一的 now 判断是否已到该帧的空闲截止时间。
bool SerialMixedFrameBuffer::ShouldSealIncompleteLocked(
    int index, std::chrono::steady_clock::time_point now) const {
  return now >= SealDeadlineLocked(index);
}

// 封帧只改变状态和完整标记，不解算、不直接触发点云回调。
void SerialMixedFrameBuffer::FinalizeReadyLocked(int index, bool complete) {
  // buf：本次操作指定的帧缓冲，可修改状态或槽位。
  auto &buf = buffers_[index];
  if (buf.state == BufferState::Idle || buf.state == BufferState::Ready ||
      buf.state == BufferState::Decoding) {
    return;
  }

  buf.complete = complete;
  buf.state = BufferState::Ready;

  // 此通知在 mutex_ 内执行，回调不得重入本类，以免死锁。
  if (!complete && on_incomplete_) {
    on_incomplete_(buf.frame_no, buf.filled_count, config_.packetsPerFrame);
  }

  cv_.notify_all();
}

// 只丢掉刚交付的上一帧，以及已经封口、不能再写的同帧包。
// 慢路残包因此不会重建上一帧；雷达重启后的新小帧号可以立刻组新帧。
bool SerialMixedFrameBuffer::IsLatePacketLocked(uint16_t frame_no) const {
  if (has_taken_frame_ && frame_no == last_taken_frame_) {
    return true;
  }
  // buf：检查是否仍保存着同一已封帧的缓冲。
  for (const auto &buf : buffers_) {
    if (buf.state != BufferState::Idle &&
        buf.state != BufferState::Assembling && buf.frame_no == frame_no) {
      return true;
    }
  }
  return false;
}

// 先找整个管道最老帧，再确认其 Ready，保证后帧不会越过旧帧交付。
int SerialMixedFrameBuffer::FindOldestReadyBufferLocked() const {
  // 管道内最小 frame_no（Assembling/Ready/Decoding）须先交付；
  // 较大帧号即使已 Ready 也等待，避免 26952 先于 26951 回调。
  // oldest_index：最老非空闲帧的下标；-1 表示管道为空。
  int oldest_index = -1;
  // i：帧缓冲数组下标，与协议帧号不是同一个概念。
  for (int i = 0; i < kBufferCount; ++i) {
    // buf：本轮扫描中的只读帧缓冲。
    const auto &buf = buffers_[i];
    if (buf.state == BufferState::Idle) continue;
    if (oldest_index < 0 ||
        IsFrameBefore(buf.frame_no, buffers_[oldest_index].frame_no)) {
      oldest_index = i;
    }
  }
  // 最老帧仍在组装或解算时，后面的 Ready 帧也不能越过它。
  return oldest_index >= 0 && buffers_[oldest_index].state == BufferState::Ready
             ? oldest_index : -1;
}

// 优先复用同帧，再申请空闲项；缓冲满时检查超时并返回背压。
int SerialMixedFrameBuffer::AcquireBufferForPushLocked(uint16_t frame_no) {
  // existing：已存在的同帧组装缓冲下标，-1 表示没有。
  const int existing = FindBufferForFrameLocked(frame_no);
  if (existing >= 0) {
    return existing;
  }

  // idle：当前可分配的空闲缓冲下标，-1 表示满载。
  const int idle = FindIdleBufferLocked();
  if (idle >= 0) {
    BeginAssemblingLocked(idle, frame_no);
    return idle;
  }

  // 超时封帧可以唤醒解算线程，但持锁期间不会有帧被归还为 Idle。
  // 因此无需再次寻找空闲项，通知后直接返回背压，等待调用方重试。
  TickTimeoutsLocked();
  return -1;
}

// 按帧内包号归位；只有新填充槽位才增加计数并刷新本帧空闲时间。
void SerialMixedFrameBuffer::WriteSlotLocked(FrameBuffer &buf,
                                             uint16_t in_frame_pkg,
                                             const uint8_t *data, size_t len,
                                             uint8_t pkg_type) {
  // 包号已由 Push 验证；断言用于发现未来内部调用违反约定的情况。
  assert(config_.packetsPerFrame > 0 && in_frame_pkg > 0 &&
         in_frame_pkg <= config_.packetsPerFrame);

  EnsureSlotCapacityLocked(buf);
  // slot_index：将从 1 起算的协议包号转换为从 0 起算的槽位下标。
  const size_t slot_index = static_cast<size_t>(in_frame_pkg - 1);
  // slot：当前协议包对应的唯一存储位置。
  auto &slot = buf.slots[slot_index];
  if (slot.filled) {
    return;
  }

  // copy_len：同时受输入长度、配置容量和物理容量限制的实际复制长度。
  const size_t copy_len =
      std::min(len, std::min(config_.maxPayload, kPointCloudPayloadMax));
  memcpy(slot.payload, data, copy_len);
  slot.len = copy_len;
  slot.pkg_type = pkg_type;
  slot.filled = true;
  ++buf.filled_count;
  const auto now = std::chrono::steady_clock::now();
  // 帧率已知时只按更大包号起算。帧率未知时，每个新包都把 105ms 重新拉开。
  std::chrono::steady_clock::time_point previous_deadline =
      std::chrono::steady_clock::time_point::max();
  if (config_.frameRateHz > 0 && buf.max_in_frame_pkg != 0) {
    previous_deadline = buf.last_packet_at + IdleTimeoutLocked(buf.max_in_frame_pkg);
  }
  const bool refresh_anchor =
      config_.frameRateHz <= 0 || in_frame_pkg > buf.max_in_frame_pkg;
  if (in_frame_pkg > buf.max_in_frame_pkg) {
    buf.max_in_frame_pkg = in_frame_pkg;
  }
  if (!refresh_anchor) {
    return;
  }
  buf.last_packet_at = now;
  if (config_.frameRateHz > 0 &&
      now + IdleTimeoutLocked(buf.max_in_frame_pkg) < previous_deadline) {
    cv_.notify_all();
  }
}

// 利用单路单调递增保证：已进入后帧或达到本帧该路末包，即结束。
bool SerialMixedFrameBuffer::HasPortFinishedFrameLocked(
    int port, uint16_t frame_no) const {
  // progress：指定串口最近一次有效观测到的位置。
  const auto &progress = port_progress_[port];
  if (!progress.valid) return false;
  if (IsFrameBefore(frame_no, progress.frame_no)) return true;
  if (progress.frame_no != frame_no) return false;

  // 与 A/B 接收过滤器保持一致，按全局包序号的奇偶性确定本路末包。
  // 500 包时 A 的末包为 499、B 为 500；奇数包数配置时还需考虑帧号奇偶。
  // last：本帧属于该串口的最后一个合法包号。
  uint32_t last = config_.packetsPerFrame;
  if (((static_cast<uint32_t>(frame_no) * config_.packetsPerFrame + last) & 1U)
      != static_cast<uint32_t>(port)) {
    --last;
  }
  return last == 0 || progress.in_frame_pkg >= last;
}

// 封帧规则前两项：全部收齐为完整帧；否则两路结束为残帧。
void SerialMixedFrameBuffer::CheckFinalizeByProgressLocked(int skip_index) {
  // i：帧缓冲数组下标，与协议帧号不是同一个概念。
  for (int i = 0; i < kBufferCount; ++i) {
    // buf：本轮扫描中的只读帧缓冲。
    const auto &buf = buffers_[i];
    if (i == skip_index || buf.state != BufferState::Assembling) continue;
    if (buf.filled_count >= config_.packetsPerFrame) {
      FinalizeReadyLocked(i, true);
    } else if (HasPortFinishedFrameLocked(0, buf.frame_no) &&
               HasPortFinishedFrameLocked(1, buf.frame_no)) {
      FinalizeReadyLocked(i, false);
    }
  }
}

// 封帧规则第三项：距本帧最大包号已达到动态空闲超时，则封残帧。
void SerialMixedFrameBuffer::TickTimeoutsLocked() {
  // now：单调时钟时间，不受系统授时或时区变化影响。
  const auto now = std::chrono::steady_clock::now();
  // i：帧缓冲数组下标，与协议帧号不是同一个概念。
  for (int i = 0; i < kBufferCount; ++i) {
    if (ShouldSealIncompleteLocked(i, now)) {
      FinalizeReadyLocked(i, false);
    }
  }
}

// 接收入口：过滤非法包、上一帧迟到包、同帧倒退包，推进单路进度并检查封帧。
bool SerialMixedFrameBuffer::Push(const uint8_t *data, size_t len,
                                  uint8_t pkg_type) {
  if (!data || len < SERIAL_PACKET_IN_FRAME_OFFSET + 2 ||
      config_.packetsPerFrame == 0) {
    return true;
  }

  // frame_no：从原始协议包读取的 16 位大端帧号。
  const uint16_t frame_no =
      SerialPacketReadU16BE(data, SERIAL_PACKET_FRAME_OFFSET);
  // in_frame_pkg：从原始包读取的帧内包号，合法范围为 1～每帧包数。
  const uint16_t in_frame_pkg =
      SerialPacketReadU16BE(data, SERIAL_PACKET_IN_FRAME_OFFSET);

  // rejected_cb：持锁期间复制的背压回调，稍后在锁外调用。
  PushRejectedHandler rejected_cb;
  // rejected：无空闲缓冲导致本包尚未写入，须向调用方返回背压。
  bool rejected = false;
  {
    // lock：接收处理期间保护两路进度和帧内容。
    std::lock_guard<std::mutex> lock(mutex_);
    if (in_frame_pkg == 0 || in_frame_pkg > config_.packetsPerFrame ||
        IsLatePacketLocked(frame_no)) return true;
    const int port = (static_cast<uint32_t>(frame_no) * config_.packetsPerFrame +
                      in_frame_pkg) & 1U;
    // 新帧号落到已交付帧之前：雷达重启/帧号回零，清两路旧进度，避免
    // 另一路残留的大帧号把新帧误判为“已经结束”。
    if (has_taken_frame_ && IsFrameBefore(frame_no, last_taken_frame_)) {
      port_progress_[0] = PortProgress{};
      port_progress_[1] = PortProgress{};
    }
    // progress：本次接收所属串口的进度；允许同包因背压重试。
    auto &progress = port_progress_[port];
    if (progress.valid && frame_no == progress.frame_no &&
        in_frame_pkg < progress.in_frame_pkg) {
      return true;
    }
    progress.valid = true;
    progress.frame_no = frame_no;
    progress.in_frame_pkg = in_frame_pkg;
    // 先推进进度：即使当前包遇到背压，也能证明该路已结束更旧帧。
    // 当前帧先跳过，必须等本包写入槽位后才能检查，避免末包尚未落槽就封帧。
    CheckFinalizeByProgressLocked(FindBufferForFrameLocked(frame_no));
    // buf_index：可写帧下标；-1 表示背压。
    const int buf_index = AcquireBufferForPushLocked(frame_no);
    if (buf_index < 0) {
      rejected = true;
      rejected_cb = on_push_rejected_;
    } else {
      // buf：本包成功申请到的可写组装帧。
      auto &buf = buffers_[buf_index];
      WriteSlotLocked(buf, in_frame_pkg, data, len, pkg_type);
      CheckFinalizeByProgressLocked();
    }
  }

  if (rejected) {
    push_reject_count_.fetch_add(1, std::memory_order_relaxed);
    if (rejected_cb) rejected_cb(frame_no, in_frame_pkg);
    return false;
  }

  return true;
}

// 非阻塞取帧：先推进超时，再把最老 Ready 帧交给解算线程。
bool SerialMixedFrameBuffer::TryTakeReadyFrame(ReadyFrameView &out) {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  TickTimeoutsLocked();

  return TakeOldestReadyFrameLocked(out);
}

// 统一取帧步骤：寻找最老 Ready 帧、填充视图、推进交付边界并转入 Decoding。
bool SerialMixedFrameBuffer::TakeOldestReadyFrameLocked(ReadyFrameView &out) {
  // ready_index：可按序交付的最老 Ready 帧下标，-1 表示暂不可交付。
  const int ready_index = FindOldestReadyBufferLocked();
  if (ready_index < 0) {
    return false;
  }
  // buf：即将交付的帧，视图直接引用其槽位而不复制原始包。
  const auto &buf = buffers_[ready_index];
  out.frame_no = buf.frame_no;
  out.packets_per_frame = config_.packetsPerFrame;
  out.filled_count = buf.filled_count;
  out.complete = buf.complete;
  out.slots = buf.slots.data();
  out.buffer_index = ready_index;
  has_taken_frame_ = true;
  last_taken_frame_ = buf.frame_no;
  buffers_[ready_index].state = BufferState::Decoding;
  return true;
}

// 阻塞取帧：通知和帧超时均可唤醒，断流时无需等待下一包到来。
bool SerialMixedFrameBuffer::WaitReadyFrame(ReadyFrameView &out, int wait_ms) {
  if (TryTakeReadyFrame(out)) {
    return true;
  }

  // lock：条件变量等待期间自动释放，醒来后重新取得的互斥锁。
  std::unique_lock<std::mutex> lock(mutex_);
  // wait_indefinitely：是否取消调用级等待上限；组帧超时仍然有效。
  const bool wait_indefinitely = wait_ms <= 0;
  // deadline：本次等待调用的截止时刻，与各帧自己的空闲截止时刻独立。
  const auto deadline =
      wait_indefinitely
          ? std::chrono::steady_clock::time_point::max()
          : std::chrono::steady_clock::now() +
                std::chrono::milliseconds(wait_ms);

  while (true) {
    TickTimeoutsLocked();
    if (TakeOldestReadyFrameLocked(out)) {
      return true;
    }

    if (abort_ready_wait_.load(std::memory_order_acquire)) {
      return false;
    }

    if (!wait_indefinitely && std::chrono::steady_clock::now() >= deadline) return false;
    // wake_at：调用截止与所有组装帧截止中的最早时刻。
    auto wake_at = deadline;
    // i：用于遍历待检查截止时间的帧缓冲下标。
    for (int i = 0; i < kBufferCount; ++i) {
      wake_at = std::min(wake_at, SealDeadlineLocked(i));
    }
    if (wake_at == std::chrono::steady_clock::time_point::max()) {
      cv_.wait(lock);
    } else {
      cv_.wait_until(lock, wake_at);
    }
  }
}

// 解算线程归还帧，仅重置元数据；槽位在下次开始组装时统一清空，旧视图随即失效。
void SerialMixedFrameBuffer::ReleaseFrame(int buffer_index) {
  // lock：本作用域内独占保护共享组帧状态，退出作用域自动解锁。
  std::lock_guard<std::mutex> lock(mutex_);
  if (buffer_index < 0 || buffer_index >= kBufferCount) {
    return;
  }
  // buf：解算线程正在归还的帧缓冲，只有 Decoding 状态才能释放。
  auto &buf = buffers_[buffer_index];
  if (buf.state != BufferState::Decoding) {
    return;
  }
  // 原始槽位暂留，但 Idle 状态不会交付或读取；复用时由 BeginAssemblingLocked 清空。
  buf.filled_count = 0;
  buf.complete = false;
  buf.state = BufferState::Idle;
  cv_.notify_all();
}

} // namespace tanway
