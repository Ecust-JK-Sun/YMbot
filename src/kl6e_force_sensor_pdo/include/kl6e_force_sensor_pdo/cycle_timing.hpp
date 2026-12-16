#pragma once

#include "kl6e_force_sensor_pdo/pdo_core.hpp"
#include <algorithm>
#include <limits>

namespace kl6e_pdo {
// Anchor only once. Later wall-clock corrections must not step the DC time base.
class DcApplicationClock {
  int64_t monotonic_anchor_, epoch_anchor_;
public:
  DcApplicationClock(int64_t monotonic_anchor, int64_t realtime_anchor)
    : monotonic_anchor_(monotonic_anchor), epoch_anchor_(realtime_anchor-946684800LL*ns_per_s) {
    if (monotonic_anchor<0 || epoch_anchor_<0)
      throw std::invalid_argument("invalid DC clock anchor");
  }
  uint64_t at(int64_t monotonic_now) const {
    if (monotonic_now<monotonic_anchor_)
      throw std::invalid_argument("DC monotonic clock moved backwards");
    return static_cast<uint64_t>(epoch_anchor_+(monotonic_now-monotonic_anchor_));
  }
  int64_t host_offset_change(int64_t monotonic_now, int64_t realtime_now) const {
    return (realtime_now-946684800LL*ns_per_s)-static_cast<int64_t>(at(monotonic_now));
  }
};

class CycleTiming {
  int64_t period_, last_send_=0;
  bool have_send_=false;
public:
  TimingStats values;
  uint64_t max_lateness_ns=0;
  explicit CycleTiming(int64_t period_ns) : period_(period_ns) {
    if (period_ns<=0) throw std::invalid_argument("cycle period must be positive");
    values.available=1;
    values.cycle_us=static_cast<uint32_t>(period_ns/1000);
  }
  void wake(int64_t actual, int64_t deadline) {
    const uint64_t late=actual>deadline ? static_cast<uint64_t>(actual-deadline) : 0;
    values.last_lateness_ns=late;
    max_lateness_ns=std::max(max_lateness_ns,late);
    if (late>static_cast<uint64_t>(period_)) ++values.late_over_period;
    constexpr uint64_t bounds[]={50000,100000,250000,500000,1000000,2000000,5000000};
    size_t bucket=0;
    while (bucket<7 && late>bounds[bucket]) ++bucket;
    ++values.wakeup_histogram[bucket];
  }
  void send(int64_t actual) {
    if (have_send_) {
      const auto interval=static_cast<uint64_t>(actual-last_send_);
      values.last_send_interval_ns=interval;
      values.max_send_interval_ns=std::max(values.max_send_interval_ns,interval);
      if (interval>static_cast<uint64_t>(period_+period_/2)) ++values.long_send_intervals;
    }
    have_send_=true;
    last_send_=actual;
  }
  void finish(int64_t start, int64_t end) {
    values.last_cycle_work_ns=static_cast<uint64_t>(std::max<int64_t>(0,end-start));
    values.max_cycle_work_ns=std::max(values.max_cycle_work_ns,values.last_cycle_work_ns);
  }
  void dc_result(uint32_t difference) {
    if (difference==std::numeric_limits<uint32_t>::max()) {
      ++values.dc_monitor_errors;
      values.dc_sync_difference_ns=-1;
    } else {
      ++values.dc_monitor_samples;
      values.dc_sync_difference_ns=difference;
      values.max_dc_sync_difference_ns=std::max(values.max_dc_sync_difference_ns,int64_t(difference));
    }
  }
  void host_offset(int64_t offset) {
    values.host_clock_offset_change_ns=offset;
    const auto absolute=offset<0 ? uint64_t(-(offset+1))+1 : uint64_t(offset);
    values.max_abs_host_clock_offset_change_ns=std::max(values.max_abs_host_clock_offset_change_ns,absolute);
  }
};
}  // namespace kl6e_pdo
