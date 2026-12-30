#pragma once

#include "SerialProtocolConstants.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

namespace tanway {

/// 原始点云包缓存配置；每帧包数由雷达配置确定。
struct SerialMixedFrameBufferConfig {
  uint32_t packetsPerFrame = 500; ///< 每帧应有的不同包号数量，合法包号为 1～该值。
  size_t maxPayload = 168; ///< 每包最多复制的字节数，还受固定槽位容量限制。
  int frameRateHz = 0; ///< 线束帧率。0 表示尚未锁定，空闲超时退回 105ms。
  /// 动态超时在理论剩余时间之外再等的时间，单位微秒。
  int frameTimeoutMarginUs = 10000;
};

/// 双路串口的原始包组帧器，本类不进行点坐标解算。
/// 前提：两路各自单调递增；A 路全局包序号为奇数，B 路为偶数。
/// 封帧条件：收齐全部包；两路均结束本帧；空闲超时。
/// 帧率已知时，超时 = (每帧包数 - 最大包号) × 单包间隔 + 配置的超时余量，更小包号不顺延。
/// 帧率未锁定时，仍为最后一个新包之后 105ms。
/// 接收线程调用 Push，单个解算线程按序取帧，处理完毕必须 ReleaseFrame。
/// 帧生命周期：Idle → Assembling → Ready → Decoding → Idle。
/// Configure/Reset 会使已取得的视图失效，调用方须确保没有并发使用旧视图。
class SerialMixedFrameBuffer {
public:
  static constexpr size_t kPointCloudPayloadMax = 168; ///< 单包固定存储容量，单位字节。
  /// 共用帧缓冲数量，供正在组装、等待解算和正在解算的帧使用。
  static constexpr int kBufferCount = 8;

  /// 单个帧内包槽位；数组下标等于帧内包号减 1。
  struct Slot {
    uint8_t payload[kPointCloudPayloadMax]{}; ///< 原始协议包字节，不是解算后的点。
    size_t len = 0; ///< 实际复制的字节数。
    uint8_t pkg_type = 0; ///< 协议包类型，随原始包保留。
    bool filled = false; ///< 是否写入过该包；重复包不覆盖、不增加计数。
  };

  /// 零拷贝只读视图；从成功取帧到 ReleaseFrame 之间有效，不拥有槽位内存。
  struct ReadyFrameView {
    uint16_t frame_no = 0; ///< 协议帧号，16 位循环递增。
    uint32_t packets_per_frame = 0; ///< 槽位总数，即理论每帧包数。
    uint32_t filled_count = 0; ///< 已写入的不同包号数量，不包含缺包。
    bool complete = false; ///< true 为收齐的完整帧，false 为缺包残帧。
    const Slot *slots = nullptr; ///< 固定包号顺序的槽位数组，缺包槽位 filled=false。
    int buffer_index = -1; ///< 帧缓冲下标，解算结束时传给 ReleaseFrame。
  };

  /// 残帧通知：帧号、实收包数、理论包数；在持锁状态调用，不得重入本类。
  using IncompleteFrameHandler =
      std::function<void(uint16_t frame_no, uint32_t filled_count,
                         uint32_t expected_count)>;
  /// 背压通知：被拒包的帧号、帧内包号；释放锁后调用。
  using PushRejectedHandler = std::function<void(uint16_t frame_no,
                                                   uint16_t in_frame_pkg)>;

  /// 按 config 预分配所有帧的包槽位，初始状态均为 Idle。
  explicit SerialMixedFrameBuffer(
      SerialMixedFrameBufferConfig config = {});

  /// 应用新配置并清空所有帧、两路进度和交付边界；不清除中止标记或拒包计数。
  void Configure(SerialMixedFrameBufferConfig config);
  /// 设置残帧封帧通知，传空函数表示关闭通知。
  void SetIncompleteFrameHandler(IncompleteFrameHandler fn);
  /// 设置缓冲耗尽通知；是否设置通知不影响 Push 的背压返回值。
  void SetPushRejectedHandler(PushRejectedHandler fn);
  /// 清空帧、两路进度、交付边界、拒包计数和中止标记，保留配置及回调。
  void Reset();

  /// data/len 为已校验的原始协议包及长度，pkg_type 为包类型。
  /// 无效、重复、属于上一帧或同帧包号倒退的包视为已消费，返回 true。
  /// 返回 false 时包未写入，调用方应保留该包并暂停读取，稍后重试。
  bool Push(const uint8_t *data, size_t len, uint8_t pkg_type);

  /// 检查超时并尝试取出管道最老帧，仅当它为 Ready 才成功。
  /// 成功时填充 out 并置为 Decoding；失败时返回 false，不等待。
  bool TryTakeReadyFrame(ReadyFrameView &out);
  /// wait_ms <= 0 表示无限等待（仍检查组帧超时）；>0 表示有限等待。
  /// 等待最老帧就绪并填充 out；自动在组帧截止时间唤醒以封残帧。
  /// wait_ms 是本次调用的等待上限，不是组帧空闲超时；中止/等待到期返回 false。
  bool WaitReadyFrame(ReadyFrameView &out, int wait_ms);
  /// 归还 buffer_index 对应的 Decoding 帧；视图此后失效，非法下标或状态直接忽略。
  /// 此处仅重置元数据，原始槽位统一在下次开始组装时清空。
  void ReleaseFrame(int buffer_index);
  /// 设置中止标记并唤醒等待者；已有可交付 Ready 帧时仍可优先取帧。
  void AbortReadyWait();

  /// 返回缓冲耗尽导致的 Push 拒绝次数，包含同一包的多次失败重试。
  uint64_t PushRejectCount() const { return push_reject_count_.load(); }

private:
  const std::chrono::milliseconds frame_idle_timeout_{105}; ///< 帧率未锁定时，最后一个新包之后的空闲时间。

  /// 状态由接收和解算线程共同维护，封帧之后不再接受同帧新包。
  enum class BufferState {
    Idle,       ///< 空闲，可分配给新帧。
    Assembling, ///< 正在收集原始包。
    Ready,      ///< 已封帧，等待按序交付。
    Decoding    ///< 已由解算线程取走，等待归还。
  };

  /// 单帧内部存储；仅 Decoding 阶段允许通过只读视图在锁外读取槽位。
  struct FrameBuffer {
    BufferState state = BufferState::Idle; ///< 当前生命周期状态。
    uint16_t frame_no = 0; ///< 协议帧号，16 位循环递增。
    std::vector<Slot> slots; ///< 按包号排列的原始包槽位，长度为每帧包数。
    uint32_t filled_count = 0; ///< 已写入的不同包号数量，不包含缺包。
    bool complete = false; ///< true 为收齐的完整帧，false 为缺包残帧。
    std::chrono::steady_clock::time_point last_packet_at{}; ///< 当前超时的起算时刻。
    uint16_t max_in_frame_pkg = 0; ///< 本帧已写入的最大包号。0 表示还没有新包。
  };

  /// 以下 Locked 函数均要求调用方已持有 mutex_，自身不重复加锁。
  /// 确保 buf 槽位数与配置一致；调整大小会清空槽位及实收数量。
  void EnsureSlotCapacityLocked(FrameBuffer &buf);

  /// 返回首个 Idle 帧缓冲下标，无空闲项返回 -1。
  int FindIdleBufferLocked() const;

  /// 查找 frame_no 对应的 Assembling 缓冲；已封帧不允许继续写入，找不到返回 -1。
  int FindBufferForFrameLocked(uint16_t frame_no) const;

  /// 清空 index 缓冲，绑定 frame_no 并启动本帧空闲计时。
  void BeginAssemblingLocked(int index, uint16_t frame_no);

  /// 将组装帧封为 Ready，complete 指定完整/残帧；残帧通知在锁内执行。
  void FinalizeReadyLocked(int index, bool complete);

  /// 复用对应组装帧或分配空闲帧；返回下标，-1 表示背压。
  /// 调用前须由 Push 排除过晚包，且检查与申请期间持续持锁。
  int AcquireBufferForPushLocked(uint16_t frame_no);

  /// 将 data 的有效字节复制到 in_frame_pkg 对应槽位，记录 len/pkg_type。
  /// 包号须已在入口验证；重复包不修改计时及计数，非法包号由断言检查。
  void WriteSlotLocked(FrameBuffer &buf, uint16_t in_frame_pkg,
                       const uint8_t *data, size_t len, uint8_t pkg_type);

  /// port 为 0(B)/1(A)：该路已到本帧末包，或已推进后续帧，则返回 true。
  bool HasPortFinishedFrameLocked(int port, uint16_t frame_no) const;

  /// 按“收齐优先、两路结束其次”检查所有组装帧。
  /// skip_index 指定暂不检查的帧，防止当前包尚未写入就把它封帧；-1 表示不跳过。
  void CheckFinalizeByProgressLocked(int skip_index = -1);

  /// 检查当前时刻，将已到动态空闲截止时间的组装帧封为残帧。
  void TickTimeoutsLocked();

  /// 包号 n 的空闲超时：(每帧包数 - n) × 帧周期 / 每帧包数 + frameTimeoutMarginUs。帧率无效时返回 105ms。
  std::chrono::microseconds IdleTimeoutLocked(uint16_t in_frame_pkg) const;

  /// 比较循环帧号 older/newer；65535 在 0 之前，要求比较距离小于半圈(32768)。
  static bool IsFrameBefore(uint16_t older, uint16_t newer);

  /// 仅允许管道最小帧号被取出；该帧未 Ready 时返回 -1，后帧不得越过。
  int FindOldestReadyBufferLocked() const;

  /// 取出最老 Ready 帧并填充 out、更新交付边界和状态；无可交付帧返回 false。
  bool TakeOldestReadyFrameLocked(ReadyFrameView &out);

  /// 刚交付的上一帧、以及已封口(Ready/Decoding)的同帧包视为过晚。
  /// 不把小于上一帧号的包一律丢掉，避免雷达重启后小帧号被卡住。
  bool IsLatePacketLocked(uint16_t frame_no) const;

  /// 返回 index 帧的空闲截止时刻；非组装状态返回最大时刻，表示不参与超时。
  std::chrono::steady_clock::time_point SealDeadlineLocked(int index) const;

  /// 判断 index 帧是否已到空闲截止时刻，now 为本轮检查共用的单调时钟时间。
  bool ShouldSealIncompleteLocked(
      int index, std::chrono::steady_clock::time_point now) const;

  SerialMixedFrameBufferConfig config_; ///< 帧配置，运行期间由 mutex_ 保护。

  IncompleteFrameHandler on_incomplete_; ///< 残帧封帧回调，可为空。

  PushRejectedHandler on_push_rejected_; ///< 背压通知回调，可为空。

  mutable std::mutex mutex_; ///< 串行保护缓冲、配置、进度及回调注册。

  std::condition_variable cv_; ///< 通知帧就绪、首个计时点、释放和停止等变化。

  FrameBuffer buffers_[kBufferCount]; ///< 所有帧的实际存储，视图直接引用这里的槽位。

  /// 单路接收进度；全局包序号 = 帧号×每帧包数+帧内包号。
  /// 即使当前包因背压尚未写入，其进度也可用于判定更旧帧已结束。
  struct PortProgress {
    bool valid = false; ///< 是否曾观察到该路有效包；首次收包前不能判断结束。
    uint16_t frame_no = 0; ///< 协议帧号，16 位循环递增。
    uint16_t in_frame_pkg = 0; ///< 该路在上述帧内的最新包号；允许同包重试。
  };

  PortProgress port_progress_[2]; ///< 两路最新有效接收进度，下标 0=B，1=A。

  bool has_taken_frame_ = false; ///< 是否已经交付过帧，避免把初始帧号 0 当作交付边界。

  uint16_t last_taken_frame_ = 0; ///< 上一帧已交付的帧号；只丢掉属于该帧的迟到包。

  std::atomic<bool> abort_ready_wait_{false}; ///< 停止等待标记，由 Reset 清除。

  std::atomic<uint64_t> push_reject_count_{0}; ///< 缓冲耗尽的累计拒绝次数，支持锁外读取。
};

} // namespace tanway
