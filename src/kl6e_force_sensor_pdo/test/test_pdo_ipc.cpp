// Uses local synthetic packets only: no EtherCAT, master reservation, or ROS.
#include "kl6e_force_sensor_pdo/pdo_ipc.hpp"
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#include <chrono>
#include <cstring>
#include <fstream>
#include <thread>

using namespace kl6e_pdo;
class PdoIpc : public ::testing::Test {
protected:
  std::string directory,path;
  Stats state;
  void SetUp() override {
    char temp[]="/tmp/kl6e_ipc_test_XXXXXX";
    auto* result=mkdtemp(temp); ASSERT_NE(result,nullptr);
    directory=result; path=directory+"/data.sock";
    state.operational=true; state.wc_state=2; state.working_counter=3;
  }
  void TearDown() override {
    unlink(path.c_str()); unlink((path+".lock").c_str()); rmdir(directory.c_str());
  }
  Sample sample(uint64_t seq=1) {
    Sample s;
    s.stamp_ns=1790000000000000000LL; s.received_mono_ns=monotonic_ns();
    s.values={1,2,3,.1f,.2f,.3f}; s.sequence=seq; s.system_time=42;
    return s;
  }
};

TEST_F(PdoIpc, CrossProcessPacketPreservesSampleAndState) {
  auto receiver=make_receiver(path);
  const auto input=sample(7);
  state.timing.available=1; state.timing.rt_priority=50; state.timing.dc_enabled=1;
  state.timing.max_send_interval_ns=6100000; state.timing.dc_sync_difference_ns=37;
  state.timing.wakeup_histogram[7]=2;
  const pid_t child=fork(); ASSERT_GE(child,0);
  if (!child) {
    try { Sender sender(path); _exit(sender.send(&input,state) ? 0 : 1); }
    catch (...) { _exit(2); }
  }
  int status=0; ASSERT_EQ(waitpid(child,&status,0),child);
  ASSERT_TRUE(WIFEXITED(status)); ASSERT_EQ(WEXITSTATUS(status),0);
  Sample output; ASSERT_TRUE(receiver->pop(output));
  EXPECT_EQ(output.sequence,7u); EXPECT_EQ(output.values,input.values);
  EXPECT_EQ(output.stamp_ns,input.stamp_ns);
  EXPECT_EQ(output.received_mono_ns,input.received_mono_ns);
  EXPECT_EQ(receiver->stats().working_counter,3u);
  EXPECT_EQ(receiver->stats().ipc_received,1u);
  EXPECT_EQ(receiver->stats().timing.rt_priority,50);
  EXPECT_EQ(receiver->stats().timing.max_send_interval_ns,6100000u);
  EXPECT_EQ(receiver->stats().timing.dc_sync_difference_ns,37);
  EXPECT_EQ(receiver->stats().timing.wakeup_histogram[7],2u);
  EXPECT_FALSE(receiver->pop(output));
}

TEST_F(PdoIpc, LegacyAcquisitionPacketsRemainReadableWithoutInventingTimingMetrics) {
  // Frozen v1 wire layout: tests an old installed acquirer against a new receiver.
  struct LegacyPacket {
    uint32_t magic=0x4b4c3645,version=1,bytes=sizeof(LegacyPacket),has_sample=1;
    uint64_t session=7,sent=1,drops=0;
    Sample sample;
    uint64_t cycles=30,invalid_cycles=0,queued=1,queue_drops=0;
    uint64_t missed_slots=0,nonfinite=0,max_lateness_ns=0;
    uint32_t operational=1,al_state=8,working_counter=3,wc_state=2;
    uint32_t system_status=0,system_time=42;
    char error[256]{};
  } packet;
  packet.sample=sample();
  auto receiver=make_receiver(path);
  int fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC,0); ASSERT_GE(fd,0);
  sockaddr_un addr{}; addr.sun_family=AF_UNIX;
  std::memcpy(addr.sun_path,path.c_str(),path.size()+1);
  EXPECT_EQ(sendto(fd,&packet,sizeof(packet),0,reinterpret_cast<const sockaddr*>(&addr),sizeof(addr)),
            static_cast<ssize_t>(sizeof(packet)));
  close(fd);
  Sample output; ASSERT_TRUE(receiver->pop(output));
  EXPECT_EQ(output.values,packet.sample.values);
  EXPECT_EQ(receiver->stats().timing.available,0u);
  EXPECT_EQ(receiver->stats().timing.dc_sync_difference_ns,-1);
  EXPECT_EQ(receiver->stats().recovery.available,0u);
}

TEST_F(PdoIpc, TimingOnlyV2PacketsRemainReadableWithoutInventingRecoveryProtection) {
  struct LegacyBase {
    uint32_t magic=0x4b4c3645,version=2,bytes=0,has_sample=1;
    uint64_t session=8,sent=1,drops=0;
    Sample sample;
    uint64_t cycles=30,invalid_cycles=0,queued=1,queue_drops=0;
    uint64_t missed_slots=0,nonfinite=0,max_lateness_ns=0;
    uint32_t operational=1,al_state=8,working_counter=3,wc_state=2;
    uint32_t system_status=0,system_time=42;
    char error[256]{};
  };
  static_assert(sizeof(LegacyBase)==432);
  struct TimingPacket { LegacyBase base; TimingStats timing; } packet;
  packet.base.bytes=sizeof(packet); packet.base.sample=sample();
  packet.timing.available=1; packet.timing.rt_priority=50;
  auto receiver=make_receiver(path);
  int fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC,0); ASSERT_GE(fd,0);
  sockaddr_un addr{}; addr.sun_family=AF_UNIX;
  std::memcpy(addr.sun_path,path.c_str(),path.size()+1);
  EXPECT_EQ(sendto(fd,&packet,sizeof(packet),0,reinterpret_cast<const sockaddr*>(&addr),sizeof(addr)),
            static_cast<ssize_t>(sizeof(packet)));
  close(fd);
  Sample output; ASSERT_TRUE(receiver->pop(output));
  EXPECT_EQ(output.values,packet.base.sample.values);
  EXPECT_EQ(receiver->stats().timing.rt_priority,50);
  EXPECT_EQ(receiver->stats().recovery.available,0u);
}

TEST_F(PdoIpc, V3FaultEpochAndRecoveryDetailsSurviveHeartbeatWithoutCreatingMeasurements) {
  auto receiver=make_receiver(path); Sender sender(path);
  state.recovery.available=1; state.recovery.attempt_limit=2;
  state.recovery.runtime_timeout_ns=500000000; state.recovery.stable_window_ns=ns_per_s;
  auto input=sample(1); ASSERT_TRUE(sender.send(&input,state));
  Sample output; ASSERT_TRUE(receiver->pop(output));
  EXPECT_EQ(receiver->stats().recovery.available,1u);
  EXPECT_EQ(receiver->stats().recovery.attempt_limit,2u);
  state.recovery.fault_epoch=4; state.recovery.phase=uint32_t(RecoveryPhase::Fault);
  state.recovery.last_fault_al_error=1; state.recovery.last_fault_master_error=1;
  state.recovery.last_reset_result=-5;
  ASSERT_TRUE(sender.send(nullptr,state)); EXPECT_FALSE(receiver->pop(output));
  const auto received=receiver->stats().recovery;
  EXPECT_EQ(received.fault_epoch,4u); EXPECT_EQ(received.phase,uint32_t(RecoveryPhase::Fault));
  EXPECT_EQ(received.last_fault_al_error,1); EXPECT_EQ(received.last_fault_master_error,1);
  EXPECT_EQ(received.last_reset_result,-5);
  EXPECT_EQ(receiver->stats().sample_sequence,1u);
}

TEST_F(PdoIpc, MissingOrStalledBridgeNeverBlocksSenderAndRestartRecovers) {
  Sender sender(path);
  auto input=sample(); EXPECT_FALSE(sender.send(&input,state));
  auto receiver=make_receiver(path);
  // A stalled consumer must cause drops rather than wait in sendto().
  const auto start=monotonic_ns();
  for (uint64_t i=1;i<=10000;++i) { input.sequence=i; sender.send(&input,state); }
  EXPECT_LT(monotonic_ns()-start,2*ns_per_s);
  EXPECT_GT(sender.drops(),1u);
  Sample output;
  while (receiver->pop(output)) {}
  input.sequence=10001; ASSERT_TRUE(sender.send(&input,state));
  ASSERT_TRUE(receiver->pop(output)); EXPECT_EQ(output.sequence,10001u);
  EXPECT_GT(receiver->stats().sequence_gaps,0u);
  receiver.reset();
  EXPECT_FALSE(sender.send(&input,state));
  receiver=make_receiver(path);
  input.sequence=10002; ASSERT_TRUE(sender.send(&input,state));
  ASSERT_TRUE(receiver->pop(output)); EXPECT_EQ(output.sequence,10002u);
}

TEST_F(PdoIpc, HeartbeatsNeverProduceMeasurementsAndSessionsCanRestart) {
  auto receiver=make_receiver(path);
  Sample output;
  uint64_t old_session=0;
  {
    Sender sender(path); auto input=sample(10);
    ASSERT_TRUE(sender.send(&input,state)); ASSERT_TRUE(receiver->pop(output));
    old_session=receiver->stats().session;
    EXPECT_TRUE(sender.send(&input,state)); EXPECT_FALSE(receiver->pop(output));
    EXPECT_EQ(receiver->stats().ipc_invalid,1u);  // Duplicate acquisition sequence.
    state.error="synthetic bus failure";
    EXPECT_TRUE(sender.send(nullptr,state)); EXPECT_FALSE(receiver->pop(output));
    EXPECT_EQ(receiver->stats().error,"synthetic bus failure");
  }
  Sender restarted(path); auto input=sample(1); state.error.clear();
  ASSERT_TRUE(restarted.send(&input,state)); ASSERT_TRUE(receiver->pop(output));
  EXPECT_NE(receiver->stats().session,old_session);
  EXPECT_TRUE(receiver->stats().error.empty());
}

TEST_F(PdoIpc, SingleReceiverAndUnrelatedFilesAreProtected) {
  {
    auto receiver=make_receiver(path);
    EXPECT_THROW(make_receiver(path),std::runtime_error);
    // Failed second constructor must not unlink the active socket.
    Sender sender(path); auto input=sample(); ASSERT_TRUE(sender.send(&input,state));
    Sample output; EXPECT_TRUE(receiver->pop(output));
  }
  { std::ofstream file(path); file<<"keep"; }
  EXPECT_THROW(make_receiver(path),std::runtime_error);
  std::ifstream file(path); std::string text; file>>text; EXPECT_EQ(text,"keep");
}

TEST_F(PdoIpc, MalformedDatagramsAreRejected) {
  auto receiver=make_receiver(path);
  int fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC,0); ASSERT_GE(fd,0);
  sockaddr_un addr{}; addr.sun_family=AF_UNIX;
  std::memcpy(addr.sun_path,path.c_str(),path.size()+1);
  char bad[2048]{};
  EXPECT_GT(sendto(fd,bad,sizeof(bad),0,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)),0);
  close(fd);
  Sample output; EXPECT_FALSE(receiver->pop(output));
  EXPECT_EQ(receiver->stats().ipc_invalid,1u);
  Sender sender(path); auto input=sample(); ASSERT_TRUE(sender.send(&input,state));
  EXPECT_TRUE(receiver->pop(output));
}
