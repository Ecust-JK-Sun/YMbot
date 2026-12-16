// PDO mapping and cycle exchange follow kl6e_force_sensor/native/kl6e_pdo_logger.cpp.
#include "kl6e_force_sensor_pdo/pdo_core.hpp"
#include "kl6e_force_sensor_pdo/cycle_timing.hpp"
#include "kl6e_force_sensor_pdo/runtime_recovery.hpp"
#include <ecrt.h>
#include <cerrno>
#include <chrono>
#include <ctime>
#include <mutex>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <thread>

namespace kl6e_pdo {
namespace {
int64_t clock_ns(clockid_t clock) {
  timespec ts{};
  if (clock_gettime(clock, &ts)) throw std::runtime_error("clock_gettime failed");
  return int64_t(ts.tv_sec)*ns_per_s+ts.tv_nsec;
}
struct Master {
  ec_master_t* ptr;
  ~Master() { if (ptr) ecrt_release_master(ptr); }
};

class Bus : public Source {
  Options options_;
  Queue<1024> queue_;
  SpscQueue<RecoveryEvent,64> events_;
  Master master_{nullptr};
  std::atomic<bool> master_ready_{false}, fault_details_needed_{false};
  std::atomic<uint64_t> fault_epoch_{0}, event_drops_{0};
  std::atomic<int> fault_al_error_{-1}, fault_master_error_{-1};
  std::atomic<int64_t> fault_flags_mono_{0};
  std::atomic<bool> stop_{false}, operational_{false};
  std::atomic<uint64_t> cycles_{0}, invalid_{0}, queued_{0}, drops_{0}, missed_{0},
    nonfinite_{0}, lateness_{0};
  std::atomic<uint32_t> al_{0}, wkc_{0}, wc_{0}, status_{0}, system_time_{0};
  mutable std::mutex error_mutex_;
  mutable std::mutex timing_mutex_;
  TimingStats timing_snapshot_;
  RecoveryStats recovery_snapshot_;
  std::string error_;
  std::thread thread_;
public:
  explicit Bus(const Options& options) : options_(options) {
    options_.validate();
    thread_ = std::thread([this] {
      try { run(); }
      catch (const std::exception& error) {
        operational_.store(false);
        std::lock_guard<std::mutex> lock(error_mutex_);
        error_ = error.what();
      }
    });
  }
  ~Bus() override { stop_.store(true); if (thread_.joinable()) thread_.join(); }
  bool pop(Sample& sample) override { return queue_.pop(sample); }
  bool pop_event(RecoveryEvent& event) override { return events_.pop(event); }
  void refresh_fault_details() override {
    // Called once per second by the non-RT process owner. The master handle
    // remains alive until this Source is destroyed, after the bus thread joins.
    if (!master_ready_.load() || !fault_details_needed_.load()) return;
    ec_slave_info_t slave{};
    if (!ecrt_master_get_slave(master_.ptr,options_.position,&slave)) {
      fault_al_error_.store((slave.al_state&0x10)!=0);
      fault_master_error_.store(slave.error_flag!=0);
      fault_flags_mono_.store(monotonic_ns());
    }
  }
  Stats stats() const override {
    Stats result;
    result.cycles=cycles_.load(); result.invalid_cycles=invalid_.load();
    result.queued=queued_.load(); result.queue_drops=drops_.load();
    result.missed_slots=missed_.load(); result.nonfinite=nonfinite_.load();
    result.max_lateness_ns=lateness_.load(); result.operational=operational_.load();
    result.al_state=al_.load(); result.working_counter=wkc_.load(); result.wc_state=wc_.load();
    result.system_status=status_.load(); result.system_time=system_time_.load();
    {
      std::lock_guard<std::mutex> lock(timing_mutex_);
      result.timing=timing_snapshot_;
      result.recovery=recovery_snapshot_;
    }
    result.recovery.fault_epoch=fault_epoch_.load();
    result.recovery.event_drops=event_drops_.load();
    result.recovery.last_fault_al_error=fault_al_error_.load();
    result.recovery.last_fault_master_error=fault_master_error_.load();
    result.recovery.flags_mono_ns=fault_flags_mono_.load();
    std::lock_guard<std::mutex> lock(error_mutex_);
    result.error=error_;
    return result;
  }
private:
  void run() {
    const auto& o=options_;
    auto& master=master_;
    master.ptr=ecrt_request_master(o.master);
    if (!master.ptr) throw std::runtime_error("cannot request master: check service, permissions and other PDO clients");
    ec_slave_info_t slave{};
    if (ecrt_master_get_slave(master.ptr, o.position, &slave))
      throw std::runtime_error("slave not discovered: check Link UP and ethercat slaves");
    if (slave.vendor_id != vendor || slave.product_code != product || slave.revision_number != revision)
      throw std::runtime_error("slave identity/revision differs from confirmed KL6E-C50 PDO layout");
    auto* domain=ecrt_master_create_domain(master.ptr);
    auto* sc=ecrt_master_slave_config(master.ptr, 0, o.position, vendor, product);
    if (!domain || !sc) throw std::runtime_error("cannot create PDO domain/slave configuration");
    ec_pdo_entry_info_t entries[] = {
      {0x7010,1,1}, {0x7010,2,1}, {0,0,14},
      {0x6000,1,32}, {0x6000,2,32}, {0x6000,3,32}, {0x6000,4,32},
      {0x6000,5,32}, {0x6000,6,32}, {0x6000,7,32}, {0x6000,8,32}};
    ec_pdo_info_t pdos[]={{0x1601,3,entries}, {0x1a00,8,entries+3}};
    ec_sync_info_t syncs[]={
      {0,EC_DIR_OUTPUT,0,nullptr,EC_WD_DISABLE}, {1,EC_DIR_INPUT,0,nullptr,EC_WD_DISABLE},
      {2,EC_DIR_OUTPUT,1,pdos,EC_WD_ENABLE}, {3,EC_DIR_INPUT,1,pdos+1,EC_WD_DISABLE},
      {0xff,EC_DIR_INVALID,0,nullptr,EC_WD_DEFAULT}};
    if (ecrt_slave_config_pdos(sc, EC_END, syncs)) throw std::runtime_error("PDO configuration failed");
    unsigned offsets[8]{}, led_offset=0, led_bit=0;
    ec_pdo_entry_reg_t regs[10]{};
    regs[0]={0,static_cast<uint16_t>(o.position),vendor,product,0x7010,1,&led_offset,&led_bit};
    for (unsigned i=0; i<8; ++i)
      regs[i+1]={0,static_cast<uint16_t>(o.position),vendor,product,0x6000,
        static_cast<uint8_t>(i+1),&offsets[i],nullptr};
    if (ecrt_domain_reg_pdo_entry_list(domain,regs) || led_bit != 0)
      throw std::runtime_error("PDO registration or LED layout invalid");
    if (ecrt_master_set_send_interval(master.ptr,o.cycle_us))
      throw std::runtime_error("cannot set bus send interval");
    if (o.dc_assign) {
      if (ecrt_slave_config_dc(sc,o.dc_assign,o.cycle_us*1000U,0,0,0) ||
          ecrt_master_select_reference_clock(master.ptr,sc))
        throw std::runtime_error("DC configuration failed");
    }
    if (ecrt_master_activate(master.ptr)) throw std::runtime_error("master activation failed");
    master_ready_.store(true);
    auto* pd=ecrt_domain_data(domain);
    if (!pd) throw std::runtime_error("no PDO process image");
    EC_WRITE_U16(pd+led_offset,0);  // Existing LED outputs only; never a sensor tare command.
    // Configure only this bus thread, after allocation/configuration, before the
    // cyclic deadline is established. The IPC/status thread keeps normal policy.
    if (o.cpu>=0) {
      cpu_set_t set;
      CPU_ZERO(&set); CPU_SET(o.cpu,&set);
      const auto rc=pthread_setaffinity_np(pthread_self(),sizeof(set),&set);
      if (rc) throw std::runtime_error(std::string("bus CPU affinity failed: ")+std::strerror(rc));
    }
    volatile char prefault_stack[64*1024]{};
    for (size_t i=0;i<sizeof(prefault_stack);i+=4096) prefault_stack[i]=0;
    (void)prefault_stack[0];
    if (o.rt_priority) {
      sched_param requested{}; requested.sched_priority=o.rt_priority;
      const auto rc=pthread_setschedparam(pthread_self(),SCHED_FIFO,&requested);
      if (rc) throw std::runtime_error(std::string("bus SCHED_FIFO failed: ")+std::strerror(rc));
    }
    const int64_t period=int64_t(o.cycle_us)*1000;
    CycleTiming timing(period);
    RuntimeRecovery recovery(o);
    sched_param applied{};
    int policy=0;
    const auto schedule_rc=pthread_getschedparam(pthread_self(),&policy,&applied);
    if (schedule_rc) throw std::runtime_error("cannot verify bus scheduling policy");
    timing.values.scheduler_policy=policy;
    timing.values.rt_priority=applied.sched_priority;
    timing.values.pinned_cpu=o.cpu;
    timing.values.memory_locked=o.lock_memory;
    timing.values.dc_enabled=o.dc_assign!=0;
    // The midpoint brackets the one-time wall clock anchor. Only monotonic
    // elapsed time advances DC thereafter; wall clock is still used for ROS stamps.
    const auto anchor_before=monotonic_ns();
    const auto realtime_anchor=clock_ns(CLOCK_REALTIME);
    const auto anchor_after=monotonic_ns();
    const DcApplicationClock application_clock((anchor_before+anchor_after)/2,realtime_anchor);
    const int64_t start=monotonic_ns();
    const int64_t sample_period=static_cast<int64_t>(ns_per_s/o.rate_hz);
    int64_t next=start+period, next_sample=start;
    int64_t next_monitor=start, next_report=start;
    bool monitor_pending=false;
    bool had_valid_sample=false;
    uint64_t sequence=0;
    while (!stop_.load()) {
      timespec deadline{static_cast<time_t>(next/ns_per_s),static_cast<long>(next%ns_per_s)};
      int rc;
      do { rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&deadline,nullptr); }
      while (rc == EINTR && !stop_.load());
      if (stop_.load()) break;
      if (rc) throw std::runtime_error("bus cycle sleep failed");
      const int64_t now=monotonic_ns();
      ++cycles_;
      timing.wake(now,next);
      lateness_.store(timing.max_lateness_ns);
      if (o.dc_assign) {
        if (ecrt_master_application_time(master.ptr,application_clock.at(now)))
          throw std::runtime_error("DC application time failed");
      }
      if (ecrt_master_receive(master.ptr)<0 || ecrt_domain_process(domain)<0)
        throw std::runtime_error("PDO receive/process failed");
      // Consume only the previously queued monitor datagram. One probe per
      // 100 ms keeps additional cyclic traffic small; failures remain telemetry.
      if (monitor_pending) {
        const auto difference=ecrt_master_sync_monitor_process(master.ptr);
        timing.dc_result(difference);
        if (difference!=std::numeric_limits<uint32_t>::max())
          timing.values.dc_monitor_last_good_mono_ns=now;
        monitor_pending=false;
      }
      ec_domain_state_t ds{};
      ec_slave_config_state_t ss{};
      if (ecrt_domain_state(domain,&ds)<0 || ecrt_slave_config_state(sc,&ss)<0)
        throw std::runtime_error("PDO state query failed");
      operational_.store(ss.operational); al_.store(ss.al_state);
      wkc_.store(ds.working_counter); wc_.store(ds.wc_state);
      const bool valid=ss.operational && ds.wc_state==EC_WC_COMPLETE;
      if (!valid) ++invalid_;
      bool new_valid_sample=false;
      Sample prepared_sample;
      if (now>=next_sample) {
        next_sample+=((now-next_sample)/sample_period+1)*sample_period;
        if (valid) {
          auto& sample=prepared_sample;
          for (unsigned i=0; i<6; ++i) sample.values[i]=EC_READ_REAL(pd+offsets[i+2]);
          if (valid_measurement(ss.operational,ds.wc_state==EC_WC_COMPLETE,sample.values)) {
            sample.stamp_ns=clock_ns(CLOCK_REALTIME);
            sample.received_mono_ns=monotonic_ns();
            sample.sequence=++sequence;
            sample.system_status=EC_READ_U32(pd+offsets[0]);
            sample.system_time=EC_READ_U32(pd+offsets[1]);
            status_.store(sample.system_status);
            system_time_.store(sample.system_time);
            had_valid_sample=true;
            new_valid_sample=true;
          } else ++nonfinite_;
        }
      }
      const auto old_phase=recovery.values.phase;
      const auto old_epoch=recovery.values.fault_epoch;
      const auto old_transitions=recovery.values.transition_count;
      const bool attempt_reset=recovery.observe(now,ss.operational,ds.wc_state==EC_WC_COMPLETE,new_valid_sample);
      fault_epoch_.store(recovery.values.fault_epoch);
      fault_details_needed_.store(recovery.values.fault_epoch &&
        recovery.values.phase!=static_cast<uint32_t>(RecoveryPhase::Recovered));
      if (attempt_reset) recovery.values.last_reset_result=ecrt_master_reset(master.ptr);
      const bool recovery_event=old_phase!=recovery.values.phase ||
        old_epoch!=recovery.values.fault_epoch || old_transitions!=recovery.values.transition_count || attempt_reset;
      if (recovery_event) {
        RecoveryEvent event;
        event.monotonic_ns=now; event.phase=recovery.values.phase;
        event.reason=recovery.values.reason; event.attempts=recovery.values.attempts;
        event.fault_epoch=recovery.values.fault_epoch;
        event.al_state=ss.al_state; event.working_counter=ds.working_counter;
        event.reset_attempted=attempt_reset;
        event.reset_result=recovery.values.last_reset_result;
        if (!events_.push(event)) ++event_drops_;
      }
      // Publish fault epoch before exposing a potentially recovered sample.
      if (new_valid_sample) {
        if (queue_.push(prepared_sample)) ++queued_; else ++drops_;
      }
      if (!had_valid_sample && now-start>o.startup_timeout_sec*ns_per_s)
        throw std::runtime_error("no valid PDO samples before startup timeout: check OP, WKC and device sync mode");
      if (o.dc_assign && (ecrt_master_sync_reference_clock(master.ptr)<0 ||
                         ecrt_master_sync_slave_clocks(master.ptr)<0))
        throw std::runtime_error("DC synchronization failed");
      if (now>=next_monitor) {
        // Observe wall clock corrections without feeding them into DC.
        const auto mono_before=monotonic_ns();
        const auto realtime=clock_ns(CLOCK_REALTIME);
        const auto mono_after=monotonic_ns();
        timing.host_offset(application_clock.host_offset_change((mono_before+mono_after)/2,realtime));
        if (o.dc_assign) {
          if (ecrt_master_sync_monitor_queue(master.ptr)<0) ++timing.values.dc_monitor_errors;
          else monitor_pending=true;
        }
        next_monitor=now+100000000LL;
      }
      if (ecrt_domain_queue(domain)<0)
        throw std::runtime_error("PDO queue failed");
      timing.send(monotonic_ns());
      if (ecrt_master_send(master.ptr)<0)
        throw std::runtime_error("PDO queue/send failed");
      next+=period;
      auto end=monotonic_ns();
      timing.finish(now,end);
      if (end>=next_report || recovery_event) {
        // Never wait for a diagnostics reader while servicing the cyclic bus.
        if (timing_mutex_.try_lock()) {
          timing.values.snapshot_mono_ns=end;
          timing_snapshot_=timing.values;
          recovery_snapshot_=recovery.values;
          timing_mutex_.unlock();
        }
        next_report=end+20000000LL;
      }
      if (end>next) {
        auto skipped=(end-next)/period+1;
        missed_.fetch_add(skipped); next+=skipped*period;
      }
    }
  }
};
}  // namespace
std::unique_ptr<Source> make_bus(const Options& options) { return std::make_unique<Bus>(options); }
}  // namespace kl6e_pdo
