// A synthetic Source is injected directly; these tests never request an EtherCAT master.
#include "kl6e_force_sensor_pdo/pdo_publisher.hpp"
#include "kl6e_force_sensor_pdo/pdo_ipc.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <unistd.h>

using namespace kl6e_pdo;
using namespace std::chrono_literals;

class FakeSource : public Source {
public:
  std::deque<Sample> pending;
  Stats state;
  FakeSource() { state.operational=true; state.wc_state=2; state.working_counter=1; }
  bool pop(Sample& result) override {
    if (pending.empty()) return false;
    result=pending.front(); pending.pop_front(); return true;
  }
  Stats stats() const override { return state; }
};

class PdoPublication : public ::testing::Test {
protected:
  std::shared_ptr<Publisher> node;
  std::shared_ptr<rclcpp::Node> helper;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr subscription;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr raw_subscription;
  std::vector<geometry_msgs::msg::WrenchStamped> received;
  std::vector<geometry_msgs::msg::WrenchStamped> raw_received;
  FakeSource* source=nullptr;
  void SetUp() override {
    rclcpp::init(0,nullptr);
    auto fake=std::make_unique<FakeSource>(); source=fake.get();
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("wrench_topic","/pdo_test/wrench"),
                                rclcpp::Parameter("raw_topic","/pdo_test/raw")});
    node=std::make_shared<Publisher>(options,std::move(fake));
    helper=std::make_shared<rclcpp::Node>("pdo_test_subscriber");
    subscription=helper->create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/pdo_test/wrench",rclcpp::SensorDataQoS(),[this](const geometry_msgs::msg::WrenchStamped& msg) {
        received.push_back(msg);
      });
    raw_subscription=helper->create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/pdo_test/raw",rclcpp::SensorDataQoS(),[this](const geometry_msgs::msg::WrenchStamped& msg) {
        raw_received.push_back(msg);
      });
    executor=std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node); executor->add_node(helper);
    ASSERT_TRUE(until([&]{return subscription->get_publisher_count()>0 && raw_subscription->get_publisher_count()>0;}));
    until([]{return false;},.1);  // Allow discovery at the publishing endpoint too.
  }
  void TearDown() override {
    executor.reset(); subscription.reset(); raw_subscription.reset(); helper.reset(); node.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
  }
  bool until(const std::function<bool()>& predicate,double seconds=2.) {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now()<deadline && rclcpp::ok()) {
      if (predicate()) return true;
      executor->spin_once(2ms);
    }
    return predicate();
  }
  Sample sample() {
    Sample result;
    result.stamp_ns=node->now().nanoseconds(); result.received_mono_ns=monotonic_ns();
    result.values={1.f,-2.f,3.f,.1f,-.2f,.3f};
    return result;
  }
  void replace_fake(bool enabled) {
    executor->remove_node(node); node.reset();
    auto fake=std::make_unique<FakeSource>(); source=fake.get();
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("wrench_topic","/pdo_test/wrench"),
                                rclcpp::Parameter("raw_topic","/pdo_test/raw"),
                                rclcpp::Parameter("lowpass_enabled",enabled)});
    node=std::make_shared<Publisher>(options,std::move(fake));
    executor->add_node(node);
    until([]{return false;},.2);
  }
  void enable_recovery(double timeout=.5,double stable=.05) {
    source->state.session=1;
    auto& r=source->state.recovery;
    r.available=1; r.phase=uint32_t(RecoveryPhase::Running);
    r.runtime_timeout_ns=int64_t(timeout*ns_per_s);
    r.stable_window_ns=int64_t(stable*ns_per_s);
    r.healthy_since_mono_ns=monotonic_ns()-ns_per_s;
  }
  std_srvs::srv::Trigger::Response::SharedPtr resume() {
    auto client=helper->create_client<std_srvs::srv::Trigger>(
      "/kl6e_pdo_publisher/resume_after_recovery");
    if (!until([&]{return client->service_is_ready();})) return {};
    auto result=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (!until([&]{return result.wait_for(0s)==std::future_status::ready;})) return {};
    return result.get();
  }
};

TEST_F(PdoPublication, PublishesSixAxesWithOriginalHostStampAndSensorFrame) {
  auto input=sample(); source->pending.push_back(input);
  ASSERT_TRUE(until([&]{return !received.empty() && !raw_received.empty();}));
  const auto& msg=received.front();
  EXPECT_EQ(rclcpp::Time(msg.header.stamp).nanoseconds(),input.stamp_ns);
  EXPECT_EQ(msg.header.frame_id,"sensor_frame");
  EXPECT_DOUBLE_EQ(msg.wrench.force.x,1.); EXPECT_DOUBLE_EQ(msg.wrench.force.y,-2.);
  EXPECT_DOUBLE_EQ(msg.wrench.force.z,3.); EXPECT_DOUBLE_EQ(msg.wrench.torque.x,double(.1f));
  EXPECT_DOUBLE_EQ(msg.wrench.torque.y,double(-.2f)); EXPECT_DOUBLE_EQ(msg.wrench.torque.z,double(.3f));
  EXPECT_EQ(msg,raw_received.front());
  until([]{return false;},.1);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);  // No old-sample repetition.
}

TEST_F(PdoPublication, RejectsIncompleteCommunicationStaleNonfiniteAndRepeatedSamples) {
  auto input=sample(); source->state.operational=false; source->pending.push_back(input);
  until([]{return false;},.02); EXPECT_TRUE(received.empty());
  source->state.operational=true; source->state.wc_state=1; source->pending.push_back(sample());
  until([]{return false;},.02); EXPECT_TRUE(received.empty());
  source->state.wc_state=2;
  input=sample(); input.stamp_ns-=ns_per_s; input.received_mono_ns-=ns_per_s;
  source->pending.push_back(input); until([]{return false;},.02); EXPECT_TRUE(received.empty());
  input=sample(); input.values[0]=std::numeric_limits<float>::infinity();
  source->pending.push_back(input); until([]{return false;},.02); EXPECT_TRUE(received.empty());
  input=sample(); source->pending.push_back(input);
  ASSERT_TRUE(until([&]{return received.size()==1;}));
  source->pending.push_back(input);
  until([]{return false;},.02); EXPECT_EQ(received.size(),1u);
  EXPECT_EQ(raw_received.size(),1u);
}

TEST_F(PdoPublication, DropsQueuedHistoryRatherThanPublishingABurst) {
  auto first=sample(); first.values[0]=1.;
  auto last=first; last.stamp_ns+=1; last.values[0]=9.;
  source->pending.push_back(first); source->pending.push_back(last);
  ASSERT_TRUE(until([&]{return !received.empty();}));
  EXPECT_EQ(received.size(),1u); EXPECT_DOUBLE_EQ(received.front().wrench.force.x,9.);
}

TEST_F(PdoPublication, LowPassSmoothsSixAxesAndRawTopicKeepsTheUnmodifiedSample) {
  auto initial=sample(); initial.values.fill(0.f); source->pending.push_back(initial);
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  auto step=sample(); source->pending.push_back(step);
  ASSERT_TRUE(until([&]{return received.size()==2 && raw_received.size()==2;}));
  const auto& filtered=received.back();
  const auto& raw=raw_received.back();
  EXPECT_EQ(filtered.header,raw.header);
  EXPECT_EQ(rclcpp::Time(filtered.header.stamp).nanoseconds(),step.stamp_ns);
  const std::array<double,6> actual{filtered.wrench.force.x,filtered.wrench.force.y,
    filtered.wrench.force.z,filtered.wrench.torque.x,filtered.wrench.torque.y,filtered.wrench.torque.z};
  const std::array<double,6> original{raw.wrench.force.x,raw.wrench.force.y,
    raw.wrench.force.z,raw.wrench.torque.x,raw.wrench.torque.y,raw.wrench.torque.z};
  for (size_t i=0;i<6;++i) {
    EXPECT_DOUBLE_EQ(original[i],double(step.values[i]));
    EXPECT_GT(actual[i]/original[i],0.); EXPECT_LT(actual[i]/original[i],1.);
    EXPECT_NEAR(actual[i]/original[i],actual[0]/original[0],1e-12);
  }
}

TEST_F(PdoPublication, DisabledFilterPublishesIdenticalRawAndMainStreams) {
  replace_fake(false);
  source->pending.push_back(sample());
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  auto step=sample(); step.values.fill(12.f); source->pending.push_back(step);
  ASSERT_TRUE(until([&]{return received.size()==2 && raw_received.size()==2;}));
  EXPECT_EQ(received.back(),raw_received.back());
  EXPECT_DOUBLE_EQ(received.back().wrench.force.x,12.);
  EXPECT_DOUBLE_EQ(received.back().wrench.torque.z,12.);
}

TEST_F(PdoPublication, LongDataGapResetsFilterAndDoesNotRepublishOldSamples) {
  source->pending.push_back(sample());
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  until([]{return false;},.55);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);
  auto input=sample(); input.values.fill(9.f); source->pending.push_back(input);
  ASSERT_TRUE(until([&]{return received.size()==2 && raw_received.size()==2;}));
  EXPECT_EQ(received.back(),raw_received.back());
  EXPECT_DOUBLE_EQ(received.back().wrench.force.x,9.);
}

TEST_F(PdoPublication, RepeatedMonotonicTimestampCannotPoisonFilterHistory) {
  auto initial=sample(); source->pending.push_back(initial);
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  auto invalid=sample(); invalid.received_mono_ns=initial.received_mono_ns;
  invalid.values.fill(999.f); source->pending.push_back(invalid);
  until([]{return false;},.02);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);
  source->pending.push_back(sample());
  ASSERT_TRUE(until([&]{return received.size()==2 && raw_received.size()==2;}));
  EXPECT_NEAR(received.back().wrench.force.x,1.,1e-12);
}

TEST_F(PdoPublication, RawAndFilteredTopicsMustRemainDistinctAfterRemapping) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("wrench_topic","/pdo_test/wrench"),
                              rclcpp::Parameter("raw_topic","/pdo_test/raw")});
  options.arguments({"--ros-args","-r","/pdo_test/raw:=/pdo_test/wrench"});
  EXPECT_THROW(std::make_shared<Publisher>(options,std::make_unique<FakeSource>()),std::invalid_argument);
}

TEST_F(PdoPublication, DiagnosticsExposeBusValidityAndTimestampConvention) {
  diagnostic_msgs::msg::DiagnosticArray::SharedPtr diagnostic;
  auto sub=helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/kl6e_pdo_publisher/diagnostics",1,[&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      diagnostic=msg;
    });
  source->state.system_status=7; source->state.system_time=42;
  ASSERT_TRUE(until([&]{return bool(diagnostic);},3.));
  ASSERT_EQ(diagnostic->status.size(),1u);
  // OP/WKC without fresh incoming samples must no longer report OK.
  EXPECT_EQ(diagnostic->status.front().level,diagnostic_msgs::msg::DiagnosticStatus::WARN);
  bool found=false;
  for (const auto& kv:diagnostic->status.front().values)
    if (kv.key=="timestamp_source") { EXPECT_EQ(kv.value,"host_pdo_receive"); found=true; }
  EXPECT_TRUE(found);
}

TEST_F(PdoPublication, DiagnosticsKeepSafeopAheadOfCachedUnchangedValuesAndExposeTiming) {
  diagnostic_msgs::msg::DiagnosticArray::SharedPtr diagnostic;
  auto sub=helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/kl6e_pdo_publisher/diagnostics",1,[&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      diagnostic=msg;
    });
  source->state.operational=false;
  source->state.al_state=4; source->state.wc_state=1;
  source->state.values_changed_mono_ns=monotonic_ns()-10*ns_per_s;
  source->state.device_time_changed_mono_ns=monotonic_ns()-10*ns_per_s;
  source->state.timing.available=1;
  source->state.timing.rt_priority=50;
  source->state.timing.max_send_interval_ns=6100000;
  source->state.timing.dc_sync_difference_ns=37;
  auto heartbeat=helper->create_wall_timer(20ms,[&]{source->state.ipc_last_mono_ns=monotonic_ns();});
  ASSERT_TRUE(until([&]{return bool(diagnostic);},3.));
  EXPECT_EQ(diagnostic->status.front().message,"Slave is not OP; no valid force samples");
  std::map<std::string,std::string> values;
  for (const auto& kv:diagnostic->status.front().values) values[kv.key]=kv.value;
  EXPECT_EQ(values["timing_available"],"1");
  EXPECT_EQ(values["rt_priority"],"50");
  EXPECT_EQ(values["max_send_interval_us"],"6100.000000");
  EXPECT_EQ(values["dc_sync_difference_ns"],"37");
}

TEST_F(PdoPublication, SocketInputPreservesExternalChangesAndRecoversAfterAcquirerRestart) {
  char temp[]="/tmp/kl6e_ros_ipc_test_XXXXXX";
  ASSERT_NE(mkdtemp(temp),nullptr);
  const std::string path=std::string(temp)+"/data.sock";
  struct Cleanup {
    std::string path,directory;
    ~Cleanup() { unlink(path.c_str()); unlink((path+".lock").c_str()); rmdir(directory.c_str()); }
  } cleanup{path,temp};
  executor->remove_node(node); node.reset(); source=nullptr;
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("wrench_topic","/pdo_test/wrench"),
                              rclcpp::Parameter("raw_topic","/pdo_test/raw"),
                              rclcpp::Parameter("socket_path",path)});
  node=std::make_shared<Publisher>(options);
  executor->add_node(node);
  until([]{return false;},.2);
  Stats state; state.operational=true; state.wc_state=2; state.working_counter=3;
  {
    Sender sender(path);
    auto input=sample(); input.sequence=1;
    ASSERT_TRUE(sender.send(&input,state));
    ASSERT_TRUE(until([&]{return received.size()==1;}));
    EXPECT_DOUBLE_EQ(received.back().wrench.force.x,1.);
    input=sample(); input.sequence=2; input.values[0]=12.f; input.values[4]=.8f;
    ASSERT_TRUE(sender.send(&input,state));
    ASSERT_TRUE(until([&]{return received.size()==2 && raw_received.size()==2;}));
    EXPECT_GT(received.back().wrench.force.x,1.);
    EXPECT_LT(received.back().wrench.force.x,12.);
    EXPECT_DOUBLE_EQ(raw_received.back().wrench.force.x,12.);
    EXPECT_DOUBLE_EQ(raw_received.back().wrench.torque.y,double(.8f));
    // Old frames arriving after a consumer pause must not be stamped as fresh.
    input=sample(); input.sequence=3;
    input.stamp_ns-=ns_per_s; input.received_mono_ns-=ns_per_s;
    ASSERT_TRUE(sender.send(&input,state));
    until([]{return false;},.03); EXPECT_EQ(received.size(),2u);
    state.error="synthetic acquirer stopped";
    ASSERT_TRUE(sender.send(nullptr,state));
    until([]{return false;},.05); EXPECT_EQ(received.size(),2u);
    EXPECT_TRUE(rclcpp::ok());  // Bridge remains alive for an independent restart.
  }
  {
    Sender restarted(path); state.error.clear();
    auto input=sample(); input.sequence=1; input.values[0]=5.f;
    ASSERT_TRUE(restarted.send(&input,state));
    ASSERT_TRUE(until([&]{return received.size()==3;}));
    EXPECT_DOUBLE_EQ(received.back().wrench.force.x,5.);
  }
  until([]{return false;},.1); EXPECT_EQ(received.size(),3u);
  executor->remove_node(node); node.reset();
}

TEST_F(PdoPublication, FaultHoldsBothTopicsUntilStableManualResumeAndResetsFilter) {
  enable_recovery(.5,.25);
  auto initial=sample(); initial.values.fill(0.f); source->pending.push_back(initial);
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  auto& r=source->state.recovery;
  r.fault_epoch=1; r.phase=uint32_t(RecoveryPhase::Fault); r.healthy_since_mono_ns=0;
  source->state.operational=false; source->state.wc_state=1;
  until([]{return false;},.02);
  auto denied=resume(); ASSERT_NE(denied,nullptr); EXPECT_FALSE(denied->success);
  source->state.operational=true; source->state.wc_state=2;
  r.phase=uint32_t(RecoveryPhase::Recovered); r.healthy_since_mono_ns=monotonic_ns();
  auto feed=helper->create_wall_timer(10ms,[&]{
    auto input=sample(); input.values.fill(9.f); source->pending.push_back(input);
    source->state.ipc_last_mono_ns=monotonic_ns();
  });
  until([]{return false;},.03);
  denied=resume(); ASSERT_NE(denied,nullptr); EXPECT_FALSE(denied->success);
  until([]{return false;},.3);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);
  auto allowed=resume(); ASSERT_NE(allowed,nullptr); EXPECT_TRUE(allowed->success)<<allowed->message;
  ASSERT_TRUE(until([&]{return received.size()>=2 && raw_received.size()>=2;}));
  EXPECT_DOUBLE_EQ(received[1].wrench.force.x,9.);
  EXPECT_DOUBLE_EQ(received[1].wrench.torque.z,9.);
  EXPECT_EQ(received[1],raw_received[1]);
}

TEST_F(PdoPublication, IpcDataGapLatchesEvenWithoutAReportedHardwareFault) {
  enable_recovery(.06);
  source->pending.push_back(sample());
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  until([]{return false;},.08);
  auto feed=helper->create_wall_timer(10ms,[&]{
    auto input=sample(); input.values.fill(8.f); source->pending.push_back(input);
  });
  until([]{return false;},.12);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);
  auto allowed=resume(); ASSERT_NE(allowed,nullptr); EXPECT_TRUE(allowed->success)<<allowed->message;
  ASSERT_TRUE(until([&]{return received.size()>=2 && raw_received.size()>=2;}));
  EXPECT_DOUBLE_EQ(received[1].wrench.force.x,8.); EXPECT_EQ(received[1],raw_received[1]);
}

TEST_F(PdoPublication, V3SessionRestartCannotSilentlyResumeForceOutput) {
  enable_recovery();
  source->pending.push_back(sample());
  ASSERT_TRUE(until([&]{return received.size()==1 && raw_received.size()==1;}));
  source->state.session=2;
  auto feed=helper->create_wall_timer(10ms,[&]{source->pending.push_back(sample());});
  until([]{return false;},.1);
  EXPECT_EQ(received.size(),1u); EXPECT_EQ(raw_received.size(),1u);
  auto allowed=resume(); ASSERT_NE(allowed,nullptr); EXPECT_TRUE(allowed->success)<<allowed->message;
  ASSERT_TRUE(until([&]{return received.size()>=2;}));
}

TEST_F(PdoPublication, ResumeServiceDoesNothingWithoutAnActiveFaultLatch) {
  auto result=resume(); ASSERT_NE(result,nullptr); EXPECT_FALSE(result->success);
  EXPECT_TRUE(received.empty()); EXPECT_TRUE(raw_received.empty());
}

TEST_F(PdoPublication, ExhaustedBudgetReportsErrorAndRetainsCachedFaultFlags) {
  enable_recovery();
  auto& r=source->state.recovery;
  r.phase=uint32_t(RecoveryPhase::Exhausted); r.fault_epoch=1;
  r.attempts=1; r.attempt_limit=1; r.last_fault_al_error=1; r.last_fault_master_error=1;
  source->state.operational=false; source->state.wc_state=1;
  diagnostic_msgs::msg::DiagnosticArray::SharedPtr diagnostic;
  auto sub=helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/kl6e_pdo_publisher/diagnostics",1,[&](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      diagnostic=msg;
    });
  auto heartbeat=helper->create_wall_timer(20ms,[&]{source->state.ipc_last_mono_ns=monotonic_ns();});
  ASSERT_TRUE(until([&]{return bool(diagnostic);},3.));
  EXPECT_EQ(diagnostic->status.front().level,diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  std::map<std::string,std::string> values;
  for (const auto& kv:diagnostic->status.front().values) values[kv.key]=kv.value;
  EXPECT_EQ(values["recovery_phase_name"],"retry_exhausted");
  EXPECT_EQ(values["recovery_attempts"],"1"); EXPECT_EQ(values["recovery_output_latched"],"1");
  EXPECT_EQ(values["last_fault_al_error"],"1");
  EXPECT_EQ(values["last_fault_master_error"],"1");
}
