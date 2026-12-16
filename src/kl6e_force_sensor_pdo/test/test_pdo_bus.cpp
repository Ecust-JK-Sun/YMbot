// Link the real bus loop against a fake ecrt API. No real master/device is opened.
#include "kl6e_force_sensor_pdo/pdo_core.hpp"
#include <ecrt.h>
#include <gtest/gtest.h>
#include <chrono>
#include <cstring>
#include <functional>
#include <limits>
#include <thread>
#include <vector>

using namespace kl6e_pdo;
namespace {
std::array<uint8_t,64> process_data{};
std::vector<uint64_t> application_times;
unsigned monitor_queued=0,monitor_read=0,send_count=0;
bool monitor_pending=false;
int configured_cycle=0,configured_assign=0,configured_send_interval=0;
std::atomic<bool> fake_op{true},fake_complete{true},fake_finite{true},fake_master_error{false};
std::atomic<bool> reset_restores_op{false};
std::atomic<unsigned> reset_calls{0};
std::atomic<int> reset_result{0};
void clear_fake() {
  process_data.fill(0); application_times.clear();
  monitor_queued=monitor_read=send_count=0; monitor_pending=false;
  configured_cycle=configured_assign=configured_send_interval=0;
  fake_op=true; fake_complete=true; fake_finite=true; fake_master_error=false;
  reset_restores_op=false; reset_calls=0; reset_result=0;
}
bool wait_for(const std::function<bool()>& predicate,double timeout=3.) {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(timeout);
  do {
    if (predicate()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  } while (std::chrono::steady_clock::now()<deadline);
  return predicate();
}
}

extern "C" {
float ecrt_read_real(const void* data) {
  const auto bits=EC_READ_U32(data);
  float value; std::memcpy(&value,&bits,sizeof(value)); return value;
}
void ecrt_write_real(void* data,float value) {
  uint32_t bits; std::memcpy(&bits,&value,sizeof(bits)); EC_WRITE_U32(data,bits);
}
ec_master_t* ecrt_request_master(unsigned int) { return reinterpret_cast<ec_master_t*>(1); }
void ecrt_release_master(ec_master_t*) {}
int ecrt_master_get_slave(ec_master_t*,uint16_t,ec_slave_info_t* s) {
  *s={}; s->vendor_id=vendor; s->product_code=product; s->revision_number=revision;
  s->al_state=fake_op.load() ? 8 : 0x14; s->error_flag=fake_master_error.load(); return 0;
}
ec_domain_t* ecrt_master_create_domain(ec_master_t*) { return reinterpret_cast<ec_domain_t*>(2); }
ec_slave_config_t* ecrt_master_slave_config(ec_master_t*,uint16_t,uint16_t,uint32_t,uint32_t) {
  return reinterpret_cast<ec_slave_config_t*>(3);
}
int ecrt_slave_config_pdos(ec_slave_config_t*,unsigned int,const ec_sync_info_t*) { return 0; }
int ecrt_domain_reg_pdo_entry_list(ec_domain_t*,const ec_pdo_entry_reg_t* regs) {
  for (unsigned i=0;regs[i].index;++i) {
    *regs[i].offset=i==0 ? 0 : 2+4*(i-1);
    if (regs[i].bit_position) *regs[i].bit_position=0;
  }
  return 0;
}
int ecrt_master_set_send_interval(ec_master_t*,size_t interval) {
  configured_send_interval=static_cast<int>(interval); return 0;
}
int ecrt_slave_config_dc(ec_slave_config_t*,uint16_t assign,uint32_t cycle,int32_t,uint32_t,int32_t) {
  configured_assign=assign; configured_cycle=cycle; return 0;
}
int ecrt_master_select_reference_clock(ec_master_t*,ec_slave_config_t*) { return 0; }
int ecrt_master_activate(ec_master_t*) { return 0; }
uint8_t* ecrt_domain_data(const ec_domain_t*) { return process_data.data(); }
int ecrt_master_application_time(ec_master_t*,uint64_t time) { application_times.push_back(time); return 0; }
int ecrt_master_receive(ec_master_t*) {
  for (unsigned i=0;i<6;++i) EC_WRITE_REAL(process_data.data()+10+4*i,
    fake_finite.load() ? float(send_count+i) : std::numeric_limits<float>::quiet_NaN());
  return 0;
}
int ecrt_domain_process(ec_domain_t*) { return 0; }
int ecrt_domain_state(const ec_domain_t*,ec_domain_state_t* s) {
  *s={}; s->working_counter=fake_complete.load() ? 3 : 1;
  s->wc_state=fake_complete.load() ? EC_WC_COMPLETE : EC_WC_INCOMPLETE; return 0;
}
int ecrt_slave_config_state(const ec_slave_config_t*,ec_slave_config_state_t* s) {
  *s={}; s->online=1; s->operational=fake_op.load(); s->al_state=fake_op.load() ? 8 : 0x14; return 0;
}
int ecrt_master_reset(ec_master_t*) {
  ++reset_calls;
  const int result=reset_result.load();
  if (!result && reset_restores_op.load()) { fake_op=true; fake_complete=true; fake_master_error=false; }
  return result;
}
int ecrt_master_sync_reference_clock(ec_master_t*) { return 0; }
int ecrt_master_sync_slave_clocks(ec_master_t*) { return 0; }
int ecrt_master_sync_monitor_queue(ec_master_t*) { ++monitor_queued; monitor_pending=true; return 0; }
uint32_t ecrt_master_sync_monitor_process(const ec_master_t*) {
  ++monitor_read;
  if (!monitor_pending) return UINT32_MAX;
  monitor_pending=false; return 37;
}
int ecrt_domain_queue(ec_domain_t*) { return 0; }
int ecrt_master_send(ec_master_t*) { ++send_count; return 0; }
}

TEST(PdoBus, CyclicLoopUsesContinuousDcTimeAndReportsTimingWithoutChangingSampleRate) {
  clear_fake();
  Options options; options.cycle_us=1000; options.dc_assign=0x300;
  auto bus=make_bus(options);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  Stats state;
  unsigned samples=0;
  do {
    Sample sample;
    while (bus->pop(sample)) {
      ++samples;
      EXPECT_GT(sample.stamp_ns,0);
      EXPECT_GT(sample.received_mono_ns,0);
    }
    state=bus->stats();
    ASSERT_TRUE(state.error.empty())<<state.error;
    if (state.timing.dc_monitor_samples>=3 && samples>=10) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  } while (std::chrono::steady_clock::now()<deadline);
  bus.reset();  // Join before reading fake API state.
  EXPECT_GE(samples,10u);
  EXPECT_EQ(configured_assign,0x300); EXPECT_EQ(configured_cycle,1000000);
  EXPECT_GE(application_times.size(),150u);
  for (size_t i=1;i<application_times.size();++i) EXPECT_GT(application_times[i],application_times[i-1]);
  EXPECT_EQ(state.timing.available,1u); EXPECT_EQ(state.timing.cycle_us,1000u);
  EXPECT_EQ(state.timing.rt_priority,0); EXPECT_EQ(state.timing.memory_locked,0u);
  EXPECT_EQ(state.timing.dc_sync_difference_ns,37);
  EXPECT_GE(state.timing.dc_monitor_samples,3u);
  EXPECT_EQ(state.timing.dc_monitor_errors,0u);
  EXPECT_GT(state.timing.last_send_interval_ns,0u);
  EXPECT_LT(monitor_queued,send_count/10); // Monitoring is not another per-cycle datagram.
  EXPECT_GT(monitor_read,0u);
}

TEST(PdoBus, TwentyMillisecondBusAndDcUseTheSamePeriodAndSampleEveryExchange) {
  clear_fake();
  Options options; options.dc_assign=0x300;
  auto bus=make_bus(options);
  unsigned samples=0;
  uint64_t last_sequence=0;
  float last_value=0.f;
  const bool ready=wait_for([&]{
    Sample sample;
    while (bus->pop(sample)) {
      if (samples) {
        EXPECT_EQ(sample.sequence,last_sequence+1);
        EXPECT_FLOAT_EQ(sample.values[0],last_value+1.f);
      }
      last_sequence=sample.sequence; last_value=sample.values[0]; ++samples;
    }
    return samples>=12 && bus->stats().timing.dc_monitor_samples>=2;
  });
  const auto state=bus->stats();
  bus.reset();
  ASSERT_TRUE(ready); EXPECT_TRUE(state.error.empty())<<state.error;
  EXPECT_EQ(configured_send_interval,20000);  // IgH interval is in microseconds.
  EXPECT_EQ(configured_assign,0x300);
  EXPECT_EQ(configured_cycle,20000000);       // SYNC0 period is in nanoseconds.
  EXPECT_EQ(state.timing.cycle_us,20000u);
  EXPECT_EQ(state.recovery.fault_epoch,0u);
  EXPECT_EQ(application_times.size(),send_count);
  EXPECT_GE(samples,12u);
  EXPECT_GE(state.cycles,samples);
}

TEST(PdoBus, DcDisabledDoesNotQueueDcTrafficAndReportsUnknownDifference) {
  clear_fake();
  auto bus=make_bus(Options{});
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  const auto state=bus->stats(); bus.reset();
  EXPECT_TRUE(state.error.empty()); EXPECT_TRUE(state.operational);
  EXPECT_TRUE(application_times.empty()); EXPECT_EQ(monitor_queued,0u);
  EXPECT_EQ(state.timing.dc_enabled,0u);
  EXPECT_EQ(state.timing.dc_sync_difference_ns,-1);
}

TEST(PdoBus, RuntimeFaultStopsSamplesRecordsCachedFlagsAndDoesNotResetByDefault) {
  clear_fake(); Options o; o.runtime_timeout_sec=.06; o.recovery_stable_sec=.05;
  auto bus=make_bus(o);
  ASSERT_TRUE(wait_for([&]{return bus->stats().queued>=2;}));
  fake_op=false; fake_complete=false; fake_master_error=true;
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.fault_epoch==1;}));
  bus->refresh_fault_details();
  const auto state=bus->stats();
  EXPECT_EQ(state.recovery.last_fault_al_error,1);
  EXPECT_EQ(state.recovery.last_fault_master_error,1);
  EXPECT_GT(state.recovery.flags_mono_ns,0);
  EXPECT_EQ(state.recovery.attempts,0u); EXPECT_EQ(reset_calls.load(),0u);
  Sample s; while (bus->pop(s)) {}
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_FALSE(bus->pop(s));
  bool fault_event=false; RecoveryEvent event;
  while (bus->pop_event(event)) if (event.fault_epoch==1) fault_event=true;
  EXPECT_TRUE(fault_event);
  fake_op=true; fake_complete=true;
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.phase==uint32_t(RecoveryPhase::Recovered);}));
  EXPECT_TRUE(bus->pop(s)); EXPECT_EQ(bus->stats().recovery.fault_epoch,1u);
  EXPECT_EQ(reset_calls.load(),0u);
}

TEST(PdoBus, ExplicitResetUsesExistingMasterOnceAndNeverReplenishesBudget) {
  clear_fake(); Options o; o.runtime_timeout_sec=.06; o.recovery_stable_sec=.05;
  o.recovery_attempts=1; o.recovery_retry_sec=1.;
  reset_restores_op=true;
  auto bus=make_bus(o);
  ASSERT_TRUE(wait_for([&]{return bus->stats().queued>=2;}));
  fake_op=false; fake_complete=false;
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.phase==uint32_t(RecoveryPhase::Recovered);}));
  EXPECT_EQ(reset_calls.load(),1u); EXPECT_EQ(bus->stats().recovery.attempts,1u);
  bool reset_event=false; RecoveryEvent event;
  while (bus->pop_event(event)) if (event.reset_attempted) {
    reset_event=true; EXPECT_EQ(event.reset_result,0); EXPECT_EQ(event.attempts,1u);
  }
  EXPECT_TRUE(reset_event);
  fake_op=false; fake_complete=false;
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.fault_epoch==2;}));
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.phase==uint32_t(RecoveryPhase::Exhausted);}));
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(reset_calls.load(),1u);
}

TEST(PdoBus, FailedResetIsReportedAndNonfiniteInputNeverBecomesForceOutput) {
  clear_fake(); Options o; o.runtime_timeout_sec=.06; o.recovery_stable_sec=.05;
  o.recovery_attempts=1; o.recovery_retry_sec=1.; reset_result=-5;
  auto bus=make_bus(o);
  ASSERT_TRUE(wait_for([&]{return bus->stats().queued>=2;}));
  fake_finite=false;
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.fault_epoch==1;}));
  Sample s; while (bus->pop(s)) {}
  ASSERT_TRUE(wait_for([&]{return bus->stats().recovery.attempts==1;}));
  EXPECT_FALSE(bus->pop(s)); EXPECT_EQ(reset_calls.load(),1u);
  EXPECT_EQ(bus->stats().recovery.last_reset_result,-5);
  EXPECT_EQ(bus->stats().recovery.reason,uint32_t(FaultReason::NoValidSamples));
}
