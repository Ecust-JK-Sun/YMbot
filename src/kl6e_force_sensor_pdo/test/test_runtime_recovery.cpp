#include "kl6e_force_sensor_pdo/runtime_recovery.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace kl6e_pdo;
namespace {
constexpr int64_t time_ms(int64_t ms) { return 10*ns_per_s+ms*1000000; }
Options options(int attempts=0) {
  Options o; o.runtime_timeout_sec=.1; o.recovery_retry_sec=1.;
  o.recovery_stable_sec=.05; o.recovery_attempts=attempts; return o;
}
uint32_t phase(RecoveryPhase p) { return static_cast<uint32_t>(p); }
uint32_t reason(FaultReason p) { return static_cast<uint32_t>(p); }
}

TEST(RuntimeRecovery, StartupFailureCannotTriggerRuntimeResetAndTransientLossIsDebounced) {
  RuntimeRecovery r(options(3));
  EXPECT_FALSE(r.observe(time_ms(0),false,false,false));
  EXPECT_FALSE(r.observe(time_ms(20000),false,false,false));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Starting)); EXPECT_EQ(r.values.attempts,0u);
  EXPECT_FALSE(r.observe(time_ms(21000),true,true,true));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Running));
  EXPECT_FALSE(r.observe(time_ms(21020),false,false,false));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Degraded));
  EXPECT_FALSE(r.observe(time_ms(21090),true,true,true));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Running));
  EXPECT_EQ(r.values.fault_epoch,0u); EXPECT_EQ(r.values.attempts,0u);
}

TEST(RuntimeRecovery, DefaultNeverResetsAndRecoveryKeepsFaultEpochForManualRelease) {
  RuntimeRecovery r(options());
  r.observe(time_ms(0),true,true,true);
  r.observe(time_ms(20),false,false,false);
  EXPECT_FALSE(r.observe(time_ms(120),false,false,false));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Fault));
  EXPECT_EQ(r.values.reason,reason(FaultReason::NotOperational));
  EXPECT_EQ(r.values.fault_epoch,1u); EXPECT_EQ(r.values.next_retry_mono_ns,0);
  EXPECT_FALSE(r.observe(time_ms(20000),false,false,false));
  EXPECT_EQ(r.values.attempts,0u);
  r.observe(time_ms(20020),true,true,true);
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Stabilizing));
  r.observe(time_ms(20040),true,true,true);
  r.observe(time_ms(20060),true,true,true);
  r.observe(time_ms(20080),true,true,true);
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Recovered)); EXPECT_EQ(r.values.fault_epoch,1u);
}

TEST(RuntimeRecovery, RetryBackoffAndLifetimeBudgetRemainBoundedAcrossRepeatedFaults) {
  RuntimeRecovery r(options(2));
  r.observe(time_ms(0),true,true,true);
  r.observe(time_ms(100),false,false,false);
  EXPECT_FALSE(r.observe(time_ms(1099),false,false,false));
  EXPECT_TRUE(r.observe(time_ms(1100),false,false,false));
  EXPECT_EQ(r.values.attempts,1u);
  EXPECT_FALSE(r.observe(time_ms(1101),false,false,false));
  EXPECT_TRUE(r.observe(time_ms(2100),false,false,false));
  EXPECT_EQ(r.values.attempts,2u);
  EXPECT_FALSE(r.observe(time_ms(3099),false,false,false));
  EXPECT_FALSE(r.observe(time_ms(3100),false,false,false));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Exhausted));
  EXPECT_EQ(r.values.next_retry_mono_ns,0);
  for (int ms=3200;ms<=3260;ms+=20) r.observe(time_ms(ms),true,true,true);
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Recovered));
  EXPECT_EQ(r.values.attempts,2u);
  EXPECT_FALSE(r.observe(time_ms(3400),false,false,false));
  EXPECT_EQ(r.values.fault_epoch,2u); EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Exhausted));
  EXPECT_FALSE(r.observe(time_ms(100000),false,false,false));
  EXPECT_EQ(r.values.attempts,2u); EXPECT_EQ(r.values.next_retry_mono_ns,0);
}

TEST(RuntimeRecovery, CompleteCounterWithoutFiniteSamplesIsStillADataFault) {
  RuntimeRecovery r(options());
  r.observe(time_ms(0),true,true,true);
  r.observe(time_ms(100),true,true,false);
  EXPECT_EQ(r.values.reason,reason(FaultReason::NoValidSamples));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Fault));
  RuntimeRecovery counter(options()); counter.observe(time_ms(0),true,true,true);
  counter.observe(time_ms(100),true,false,false);
  EXPECT_EQ(counter.values.reason,reason(FaultReason::IncompleteCounter));
}

TEST(RuntimeRecovery, ANewSampleAfterSchedulerPauseCannotHideTheFault) {
  RuntimeRecovery r(options());
  r.observe(time_ms(0),true,true,true);
  r.observe(time_ms(500),true,true,true);
  EXPECT_EQ(r.values.fault_epoch,1u);
  EXPECT_EQ(r.values.fault_since_mono_ns,time_ms(0));
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Stabilizing));
  r.observe(time_ms(520),true,true,true);
  r.observe(time_ms(530),true,false,false);
  EXPECT_EQ(r.values.healthy_since_mono_ns,0);
  r.observe(time_ms(540),true,true,true);
  r.observe(time_ms(560),true,true,true);
  r.observe(time_ms(580),true,true,true);
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Stabilizing));
  r.observe(time_ms(600),true,true,true);
  EXPECT_EQ(r.values.phase,phase(RecoveryPhase::Recovered));
}

TEST(RuntimeRecovery, InvalidRetryAndTimeoutConfigurationsFailBeforeHardwareAccess) {
  auto o=options(); o.recovery_attempts=11; EXPECT_THROW(RuntimeRecovery r(o),std::invalid_argument);
  o=options(); o.recovery_attempts=-1; EXPECT_THROW(o.validate(),std::invalid_argument);
  o=options(); o.recovery_retry_sec=.5; EXPECT_THROW(o.validate(),std::invalid_argument);
  o=options(); o.runtime_timeout_sec=.01; EXPECT_THROW(o.validate(),std::invalid_argument);
  o=options(); o.runtime_timeout_sec=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(RuntimeRecovery r(o),std::invalid_argument);
  o=options(); o.rate_hz=10.; EXPECT_THROW(o.validate(),std::invalid_argument);
  o=options(); o.recovery_stable_sec=0.; EXPECT_THROW(o.validate(),std::invalid_argument);
}

TEST(RecoveryGate, FreshStableSamplesDoNotAutomaticallyReleaseAFaultOrSessionChange) {
  RuntimeRecovery r(options()); RecoveryGate gate;
  r.observe(time_ms(0),true,true,true); gate.observe(1,r.values); EXPECT_FALSE(gate.latched);
  r.observe(time_ms(100),false,false,false); gate.observe(1,r.values); EXPECT_TRUE(gate.latched);
  EXPECT_FALSE(gate.ready(time_ms(100),time_ms(0),.2,1,false,false,r.values));
  for (int ms=200;ms<=260;ms+=20) r.observe(time_ms(ms),true,true,true);
  gate.observe(1,r.values);
  EXPECT_TRUE(gate.ready(time_ms(260),time_ms(260),.2,1,true,true,r.values));
  EXPECT_TRUE(gate.latched);
  EXPECT_FALSE(gate.ready(time_ms(1000),time_ms(260),.2,1,true,true,r.values));
  gate.latched=false; gate.observe(2,r.values); EXPECT_TRUE(gate.latched);
  gate.latched=false; gate.observe(2,RecoveryStats{}); EXPECT_TRUE(gate.latched);
}

TEST(RecoveryGate, StartingDuringAnExistingFaultRetainsProtectionAndLegacyIsExplicit) {
  RecoveryGate gate;
  gate.observe(1,RecoveryStats{}); EXPECT_FALSE(gate.latched);
  RuntimeRecovery r(options()); r.observe(time_ms(0),true,true,true);
  r.observe(time_ms(100),false,false,false);
  gate.observe(2,r.values); EXPECT_TRUE(gate.latched);
  EXPECT_FALSE(gate.ready(time_ms(200),time_ms(200),.2,2,true,true,r.values));
  r.values.phase=phase(RecoveryPhase::Recovered); r.values.healthy_since_mono_ns=time_ms(100);
  EXPECT_TRUE(gate.ready(time_ms(200),time_ms(200),.2,2,true,true,r.values));
  r.values.stable_window_ns=0;
  EXPECT_FALSE(gate.ready(time_ms(200),time_ms(200),.2,2,true,true,r.values));
}
