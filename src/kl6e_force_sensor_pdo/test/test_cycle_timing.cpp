#include "kl6e_force_sensor_pdo/cycle_timing.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace kl6e_pdo;

TEST(CycleTiming, DcClockFollowsMonotonicElapsedTimeAcrossWallClockSteps) {
  constexpr int64_t mono=5000000000LL, wall=1790000000000000000LL;
  DcApplicationClock clock(mono,wall);
  const auto initial=clock.at(mono);
  EXPECT_EQ(clock.at(mono+1000000),initial+1000000);
  EXPECT_EQ(clock.host_offset_change(mono+1000000,wall+1000000+ns_per_s),ns_per_s);
  EXPECT_EQ(clock.host_offset_change(mono+2000000,wall+2000000-ns_per_s),-ns_per_s);
  EXPECT_EQ(clock.at(mono+2000000),initial+2000000);
  // Missed slots advance real elapsed time, rather than inventing one cycle.
  EXPECT_EQ(clock.at(mono+16000000),initial+16000000);
  EXPECT_THROW(clock.at(mono-1),std::invalid_argument);
}

TEST(CycleTiming, WakeupDistributionAndSendGapsRemainDistinctFromCycleWork) {
  CycleTiming t(1000000);
  t.wake(1020000,1000000);
  t.wake(2150000,2000000);
  t.wake(9000000,3000000);
  EXPECT_EQ(t.values.wakeup_histogram[0],1u);
  EXPECT_EQ(t.values.wakeup_histogram[2],1u);
  EXPECT_EQ(t.values.wakeup_histogram[7],1u);
  EXPECT_EQ(t.values.late_over_period,1u);
  EXPECT_EQ(t.max_lateness_ns,6000000u);
  t.send(1050000); t.send(2050000); t.send(9100000);
  EXPECT_EQ(t.values.last_send_interval_ns,7050000u);
  EXPECT_EQ(t.values.max_send_interval_ns,7050000u);
  EXPECT_EQ(t.values.long_send_intervals,1u);
  t.finish(9000000,9200000);
  EXPECT_EQ(t.values.last_cycle_work_ns,200000u);
}

TEST(CycleTiming, DcReadFailureIsUnknownAndDoesNotBecomeAZeroOffset) {
  CycleTiming t(1000000);
  EXPECT_EQ(t.values.dc_sync_difference_ns,-1);
  t.dc_result(23); t.dc_result(11);
  EXPECT_EQ(t.values.dc_sync_difference_ns,11);
  EXPECT_EQ(t.values.max_dc_sync_difference_ns,23);
  t.dc_result(std::numeric_limits<uint32_t>::max());
  EXPECT_EQ(t.values.dc_sync_difference_ns,-1);
  EXPECT_EQ(t.values.dc_monitor_samples,2u);
  EXPECT_EQ(t.values.dc_monitor_errors,1u);
  t.host_offset(-1000000000); t.host_offset(500);
  EXPECT_EQ(t.values.host_clock_offset_change_ns,500);
  EXPECT_EQ(t.values.max_abs_host_clock_offset_change_ns,1000000000u);
}

TEST(CycleTiming, InvalidClockAnchorsAndPeriodsAreRejected) {
  EXPECT_THROW(DcApplicationClock(-1,1790000000000000000LL),std::invalid_argument);
  EXPECT_THROW(DcApplicationClock(1,0),std::invalid_argument);
  EXPECT_THROW(CycleTiming(0),std::invalid_argument);
}
