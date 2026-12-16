#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <string>

namespace kl6e_pdo {
constexpr uint32_t vendor = 0x00000666, product = 0x26483052, revision = 0x00020111;
constexpr int64_t ns_per_s = 1000000000LL;

struct Options {
  int master = 0, position = 0, cycle_us = 20000, dc_assign = 0;
  int rt_priority = 0, cpu = -1, lock_memory = 0;
  int recovery_attempts = 0;
  double rate_hz = 50., startup_timeout_sec = 10.;
  double runtime_timeout_sec = .5, recovery_retry_sec = 5., recovery_stable_sec = 1.;
  void validate() const {
    if (master < 0 || master > 65535 || position < 0 || position > 65535 ||
        cycle_us < 1 || cycle_us > 1000000 || dc_assign < 0 || dc_assign > 65535 ||
        rt_priority < 0 || rt_priority > 99 || cpu < -1 || cpu > 1023 ||
        (lock_memory != 0 && lock_memory != 1) ||
        recovery_attempts < 0 || recovery_attempts > 10 ||
        !std::isfinite(runtime_timeout_sec) || runtime_timeout_sec < .05 || runtime_timeout_sec > 60. ||
        !std::isfinite(recovery_retry_sec) || recovery_retry_sec < 1. || recovery_retry_sec > 3600. ||
        !std::isfinite(recovery_stable_sec) || recovery_stable_sec < .05 || recovery_stable_sec > 60. ||
        !std::isfinite(rate_hz) || rate_hz < .001 || rate_hz > 1e6/cycle_us ||
        runtime_timeout_sec*rate_hz <= 2. ||
        !std::isfinite(startup_timeout_sec) || startup_timeout_sec <= 0) {
      throw std::invalid_argument("invalid PDO options: check rate, RT settings and recovery limits (attempts 0..10, retry >=1s, runtime timeout >2 sample periods)");
    }
  }
};

// Fixed-width telemetry is also carried by the local IPC protocol. All durations
// describe host calls, not hardware ADC timestamps or on-wire packet timing.
struct TimingStats {
  uint32_t available = 0, cycle_us = 0, dc_enabled = 0, memory_locked = 0;
  int32_t scheduler_policy = 0, rt_priority = 0, pinned_cpu = -1;
  uint32_t reserved = 0;
  uint64_t last_lateness_ns = 0, late_over_period = 0;
  uint64_t last_send_interval_ns = 0, max_send_interval_ns = 0, long_send_intervals = 0;
  uint64_t last_cycle_work_ns = 0, max_cycle_work_ns = 0;
  std::array<uint64_t,8> wakeup_histogram{};
  int64_t dc_sync_difference_ns = -1, max_dc_sync_difference_ns = -1;
  uint64_t dc_monitor_samples = 0, dc_monitor_errors = 0;
  int64_t snapshot_mono_ns = 0, dc_monitor_last_good_mono_ns = 0;
  int64_t host_clock_offset_change_ns = 0;
  uint64_t max_abs_host_clock_offset_change_ns = 0;
};

struct Sample {
  int64_t stamp_ns = 0, received_mono_ns = 0;
  std::array<float, 6> values{};
  uint64_t sequence = 0;
  uint32_t system_time = 0, system_status = 0;
};

enum class RecoveryPhase : uint32_t {
  Starting=0, Running=1, Degraded=2, Fault=3, Retrying=4,
  Stabilizing=5, Recovered=6, Exhausted=7
};
enum class FaultReason : uint32_t { None=0, NotOperational=1, IncompleteCounter=2, NoValidSamples=3 };
struct RecoveryStats {
  uint32_t available=0, phase=0, reason=0, attempts=0, attempt_limit=0;
  int32_t last_reset_result=0, last_fault_al_error=-1, last_fault_master_error=-1;
  uint64_t fault_epoch=0, transition_count=0, event_drops=0;
  int64_t last_valid_mono_ns=0, fault_since_mono_ns=0, healthy_since_mono_ns=0;
  int64_t next_retry_mono_ns=0, flags_mono_ns=0, stable_window_ns=0, runtime_timeout_ns=0;
};
struct RecoveryEvent {
  int64_t monotonic_ns=0;
  uint32_t phase=0, reason=0, attempts=0, al_state=0, working_counter=0;
  int32_t reset_result=0;
  uint32_t reset_attempted=0;
  uint64_t fault_epoch=0;
};

inline bool valid_measurement(bool operational, bool complete,
                              const std::array<float, 6>& values) {
  if (!operational || !complete) return false;
  for (float value : values) if (!std::isfinite(value)) return false;
  return true;
}

// Exactly one producer (bus thread) and one consumer (acquisition process).
template<class T, size_t Capacity> class SpscQueue {
  static_assert(Capacity >= 2);
  std::array<T, Capacity> data_{};
  std::atomic<size_t> head_{0}, tail_{0};
public:
  bool push(const T& sample) {
    auto head = head_.load(std::memory_order_relaxed);
    auto next = (head+1)%Capacity;
    if (next == tail_.load(std::memory_order_acquire)) return false;
    data_[head] = sample;
    head_.store(next, std::memory_order_release);
    return true;
  }
  bool pop(T& sample) {
    auto tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) return false;
    sample = data_[tail];
    tail_.store((tail+1)%Capacity, std::memory_order_release);
    return true;
  }
};
template<size_t Capacity> using Queue=SpscQueue<Sample,Capacity>;

struct Stats {
  TimingStats timing;
  RecoveryStats recovery;
  uint64_t cycles = 0, invalid_cycles = 0, queued = 0, queue_drops = 0;
  uint64_t missed_slots = 0, nonfinite = 0, max_lateness_ns = 0;
  bool operational = false;
  uint32_t al_state = 0, working_counter = 0, wc_state = 0, system_status = 0, system_time = 0;
  uint64_t session = 0, sample_sequence = 0, ipc_sent = 0, ipc_drops = 0;
  uint64_t ipc_received = 0, ipc_invalid = 0, sequence_gaps = 0;
  int64_t ipc_last_mono_ns = 0, values_changed_mono_ns = 0, device_time_changed_mono_ns = 0;
  std::string error;
};

class Source {
public:
  virtual ~Source() = default;
  virtual bool pop(Sample&) = 0;
  virtual Stats stats() const = 0;
  virtual bool pop_event(RecoveryEvent&) { return false; }
  // Optional cached fault details, queried by the non-realtime owner only.
  virtual void refresh_fault_details() {}
};

// Hardware acquisition is started only by this explicit factory.
std::unique_ptr<Source> make_bus(const Options& options);
inline int64_t monotonic_ns() {
  timespec ts{};
  if (clock_gettime(CLOCK_MONOTONIC,&ts)) throw std::runtime_error("clock_gettime failed");
  return int64_t(ts.tv_sec)*ns_per_s+ts.tv_nsec;
}
}  // namespace kl6e_pdo
