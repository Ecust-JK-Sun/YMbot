// Deliberately no ROS headers or DDS calls in this executable.
#include "kl6e_force_sensor_pdo/pdo_ipc.hpp"
#include "kl6e_force_sensor_pdo/runtime_recovery.hpp"
#include <chrono>
#include <csignal>
#include <iostream>
#include <cstring>
#include <cstdio>
#include <filesystem>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <thread>

namespace {
volatile std::sig_atomic_t stopped=0;
void stop(int) { stopped=1; }

// Only the ordinary-priority process owner writes this file. Never called by
// the cyclic bus thread. O_EXCL preserves earlier diagnostic evidence.
class EventLog {
  FILE* file_=nullptr;
  void check(bool ok) {
    if (!ok && file_) {
      std::cerr<<"Recovery event log write failed; disabling file output\n";
      std::fclose(file_); file_=nullptr;
    }
  }
  static long long wall_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }
public:
  explicit EventLog(const std::string& path) {
    if (path.empty()) return;
    const std::filesystem::path destination(path);
    if (destination.has_parent_path()) std::filesystem::create_directories(destination.parent_path());
    const auto fd=open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC|O_NOFOLLOW,0644);
    if (fd<0) throw std::runtime_error(std::string("create event log (requires a new file): ")+std::strerror(errno));
    file_=fdopen(fd,"w");
    if (!file_) { close(fd); throw std::runtime_error("fdopen event log failed"); }
  }
  ~EventLog() { if (file_) std::fclose(file_); }
  void event(const kl6e_pdo::RecoveryEvent& e) {
    if (!file_) return;
    check(std::fprintf(file_,
      "{\"type\":\"transition\",\"logged_wall_ns\":%lld,\"event_mono_ns\":%lld,"
      "\"phase\":\"%s\",\"reason\":\"%s\",\"fault_epoch\":%llu,\"attempts\":%u,"
      "\"al_state\":%u,\"wkc\":%u,\"reset_attempted\":%u,\"reset_result\":%d}\n",
      wall_ns(),static_cast<long long>(e.monotonic_ns),kl6e_pdo::recovery_phase_name(e.phase),
      kl6e_pdo::fault_reason_name(e.reason),static_cast<unsigned long long>(e.fault_epoch),
      e.attempts,e.al_state,e.working_counter,e.reset_attempted,e.reset_result)>=0);
  }
  void status(const kl6e_pdo::Stats& s,int64_t now) {
    if (!file_) return;
    const auto& r=s.recovery;
    check(std::fprintf(file_,
      "{\"type\":\"status\",\"logged_wall_ns\":%lld,\"mono_ns\":%lld,"
      "\"phase\":\"%s\",\"reason\":\"%s\",\"fault_epoch\":%llu,\"attempts\":%u,\"attempt_limit\":%u,"
      "\"op\":%u,\"al_state\":%u,\"wkc\":%u,\"wc_state\":%u,\"last_valid_mono_ns\":%lld,"
      "\"cached_al_error\":%d,\"cached_master_error\":%d,\"flags_mono_ns\":%lld,\"event_drops\":%llu}\n",
      wall_ns(),static_cast<long long>(now),kl6e_pdo::recovery_phase_name(r.phase),
      kl6e_pdo::fault_reason_name(r.reason),static_cast<unsigned long long>(r.fault_epoch),
      r.attempts,r.attempt_limit,unsigned(s.operational),s.al_state,s.working_counter,s.wc_state,
      static_cast<long long>(r.last_valid_mono_ns),r.last_fault_al_error,r.last_fault_master_error,
      static_cast<long long>(r.flags_mono_ns),static_cast<unsigned long long>(r.event_drops))>=0);
    flush();
  }
  void flush() { if (file_) check(std::fflush(file_)==0); }
};
}

int main(int argc,char** argv) {
  try {
    kl6e_pdo::Options options;
    std::string socket_path=kl6e_pdo::default_socket_path;
    std::string event_log_path;
    for (int i=1;i<argc;++i) {
      const std::string key=argv[i];
      if (key=="--help") {
        std::cout<<"kl6e_pdo_acquirer [--master 0] [--position 0] [--cycle-us 20000] "
          "[--rate 50] [--socket /tmp/kl6e_pdo.sock] [--startup-timeout 10] [--dc-assign 0] "
          "[--rt-priority 0] [--cpu -1] [--lock-memory 0] "
          "[--runtime-timeout 0.5] [--recovery-attempts 0] [--recovery-retry-sec 5] "
          "[--recovery-stable-sec 1] [--event-log NEW_PATH]\n"
          "Automatic reset is disabled by default; attempts are limited over this process lifetime.\n"
          "After a runtime fault, the ROS bridge requires manual resume_after_recovery.\n";
        return 0;
      }
      if (++i>=argc) throw std::invalid_argument("missing value for "+key);
      const std::string value=argv[i];
      size_t end=0;
      if (key=="--socket") { socket_path=value; continue; }
      if (key=="--event-log") { event_log_path=value; continue; }
      if (key=="--rate" || key=="--startup-timeout" || key=="--runtime-timeout" ||
          key=="--recovery-retry-sec" || key=="--recovery-stable-sec") {
        const double number=std::stod(value,&end);
        if (end!=value.size()) throw std::invalid_argument("invalid number: "+value);
        if (key=="--rate") options.rate_hz=number;
        else if (key=="--startup-timeout") options.startup_timeout_sec=number;
        else if (key=="--runtime-timeout") options.runtime_timeout_sec=number;
        else if (key=="--recovery-retry-sec") options.recovery_retry_sec=number;
        else options.recovery_stable_sec=number;
      } else {
        const int number=std::stoi(value,&end,0);
        if (end!=value.size()) throw std::invalid_argument("invalid integer: "+value);
        if (key=="--master") options.master=number;
        else if (key=="--position") options.position=number;
        else if (key=="--cycle-us") options.cycle_us=number;
        else if (key=="--dc-assign") options.dc_assign=number;
        else if (key=="--rt-priority") options.rt_priority=number;
        else if (key=="--cpu") options.cpu=number;
        else if (key=="--lock-memory") options.lock_memory=number;
        else if (key=="--recovery-attempts") options.recovery_attempts=number;
        else throw std::invalid_argument("unknown option: "+key);
      }
    }
    options.validate();
    kl6e_pdo::Sender sender(socket_path);
    EventLog event_log(event_log_path);
    std::signal(SIGINT,stop); std::signal(SIGTERM,stop);
    if (options.lock_memory && mlockall(MCL_CURRENT|MCL_FUTURE))
      throw std::runtime_error(std::string("mlockall failed: ")+std::strerror(errno));
    auto source=kl6e_pdo::make_bus(options);
    std::cerr<<"PDO acquisition only: master="<<options.master<<", position="<<options.position
      <<", bus="<<1e6/options.cycle_us<<"Hz, samples="<<options.rate_hz
      <<"Hz -> "<<socket_path<<" (nonblocking; ROS bridge may start later)\n";
    std::cerr<<"Runtime fault timeout="<<options.runtime_timeout_sec
      <<"s, reset budget="<<options.recovery_attempts
      <<", retry delay="<<options.recovery_retry_sec<<"s, stable window="<<options.recovery_stable_sec
      <<"s; recovered ROS output requires manual release\n";
    int64_t next_status=0;
    while (!stopped) {
      kl6e_pdo::Sample sample,latest;
      unsigned count=0;
      while (count<1024 && source->pop(sample)) { latest=sample; ++count; }
      const auto now=kl6e_pdo::monotonic_ns();
      if (now>=next_status) source->refresh_fault_details();
      const auto state=source->stats();
      kl6e_pdo::RecoveryEvent event;
      for (unsigned i=0;i<64 && source->pop_event(event);++i) {
        event_log.event(event);
        std::cerr<<"recovery: "<<kl6e_pdo::recovery_phase_name(event.phase)
          <<" reason="<<kl6e_pdo::fault_reason_name(event.reason)
          <<" fault_epoch="<<event.fault_epoch<<" attempts="<<event.attempts;
        if (event.reset_attempted) std::cerr<<" reset_result="<<event.reset_result;
        std::cerr<<'\n';
      }
      if (!state.error.empty()) {
        sender.send(nullptr,state);
        std::cerr<<"PDO stopped: "<<state.error<<'\n';
        event_log.status(state,now);
        return 1;
      }
      if (count && now-latest.received_mono_ns<=200000000LL)
        sender.send(&latest,state);
      // Status continues during OP/WKC loss; never synthesize a force measurement.
      if (now>=next_status) {
        sender.send(nullptr,state);
        next_status=now+kl6e_pdo::ns_per_s;
        event_log.status(state,now);
        std::cerr<<"cycles="<<state.cycles<<" OP="<<state.operational
          <<" WKC="<<state.working_counter<<" WC_state="<<state.wc_state
          <<" systemTime="<<state.system_time<<" ipc_sent="<<sender.sent()
          <<" ipc_drops="<<sender.drops()<<" bus_queue_drops="<<state.queue_drops<<'\n';
        std::cerr<<"runtime: "<<kl6e_pdo::recovery_phase_name(state.recovery.phase)
          <<" fault_epoch="<<state.recovery.fault_epoch<<" resets="<<state.recovery.attempts
          <<'/'<<state.recovery.attempt_limit<<" cached_AL_error="<<state.recovery.last_fault_al_error
          <<" cached_master_error="<<state.recovery.last_fault_master_error
          <<" event_drops="<<state.recovery.event_drops<<'\n';
        if (state.timing.available)
          std::cerr<<"timing: FIFO_priority="<<state.timing.rt_priority
            <<" cpu="<<state.timing.pinned_cpu<<" memory_locked="<<state.timing.memory_locked
            <<" last_late_us="<<state.timing.last_lateness_ns/1000.
            <<" max_late_us="<<state.max_lateness_ns/1000.
            <<" send_interval_us="<<state.timing.last_send_interval_ns/1000.
            <<" max_send_interval_us="<<state.timing.max_send_interval_ns/1000.
            <<" DC_difference_ns="<<state.timing.dc_sync_difference_ns
            <<" DC_monitor_errors="<<state.timing.dc_monitor_errors<<'\n';
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    source.reset();  // Releases the master; the bridge reports absence without repeating old values.
    return 0;
  } catch (const std::exception& error) {
    std::cerr<<"PDO acquisition failed: "<<error.what()<<'\n'; return 1;
  }
}
