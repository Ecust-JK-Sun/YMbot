#include "kl6e_force_sensor_pdo/pdo_publisher.hpp"
#include "kl6e_force_sensor_pdo/pdo_ipc.hpp"
#include <chrono>
#include <utility>
#include <algorithm>

namespace kl6e_pdo {
Publisher::Publisher(const rclcpp::NodeOptions& options, std::unique_ptr<Source> source)
  : Node("kl6e_pdo_publisher",options) {
  rcl_interfaces::msg::ParameterDescriptor readonly;
  readonly.read_only=true;
  const auto path=declare_parameter<std::string>("socket_path",default_socket_path,readonly);
  // Old single-process commands must fail clearly instead of silently losing hardware options.
  for (const auto& p:options.parameter_overrides()) {
    if (p.get_name()=="master" || p.get_name()=="position" || p.get_name()=="cycle_us" ||
        p.get_name()=="dc_assign" || p.get_name()=="rate_hz" || p.get_name()=="startup_timeout_sec" ||
        p.get_name()=="rt_priority" || p.get_name()=="cpu" || p.get_name()=="lock_memory" ||
        p.get_name()=="recovery_attempts" || p.get_name()=="runtime_timeout_sec" ||
        p.get_name()=="recovery_retry_sec" || p.get_name()=="recovery_stable_sec")
      throw std::invalid_argument("PDO hardware options moved to kl6e_pdo_acquirer; see package README");
  }
  frame_=declare_parameter<std::string>("frame_id","sensor_frame",readonly);
  auto topic=declare_parameter<std::string>("wrench_topic","/kl6e/wrench",readonly);
  auto raw_topic=declare_parameter<std::string>("raw_topic","/kl6e/wrench_raw",readonly);
  lowpass_enabled_=declare_parameter<bool>("lowpass_enabled",true,readonly);
  lowpass_cutoff_hz_=declare_parameter<double>("lowpass_cutoff_hz",1.,readonly);
  lowpass_reset_gap_sec_=declare_parameter<double>("lowpass_reset_gap_sec",.5,readonly);
  lowpass_=WrenchLowPass(lowpass_cutoff_hz_,lowpass_reset_gap_sec_);
  max_age_=declare_parameter<double>("max_data_age_sec",.2,readonly);
  if (frame_.find_first_not_of(" \t\n")==std::string::npos ||
      topic.find_first_not_of(" \t\n")==std::string::npos ||
      raw_topic.find_first_not_of(" \t\n")==std::string::npos ||
      !std::isfinite(max_age_) || max_age_<=0)
    throw std::invalid_argument("nonempty frame/topics and positive max_data_age_sec required");
  if (get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("host PDO timestamps require use_sim_time=false");
  output_=create_publisher<geometry_msgs::msg::WrenchStamped>(topic,rclcpp::SensorDataQoS().keep_last(1));
  raw_output_=create_publisher<geometry_msgs::msg::WrenchStamped>(raw_topic,rclcpp::SensorDataQoS().keep_last(1));
  if (std::string(output_->get_topic_name())==raw_output_->get_topic_name())
    throw std::invalid_argument("wrench_topic and raw_topic must resolve to different topics");
  diagnostics_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/diagnostics",1);
  diagnostic_mono_=monotonic_ns();
  // This process never opens an EtherCAT master. Tests can inject a synthetic Source.
  source_=source ? std::move(source) : make_receiver(path);
  publish_timer_=create_wall_timer(std::chrono::milliseconds(2),[this]{publish_pending();});
  diagnostic_timer_=create_wall_timer(std::chrono::seconds(1),[this]{publish_diagnostics();});
  resume_service_=create_service<std_srvs::srv::Trigger>("~/resume_after_recovery",
    [this](std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      const auto state=source_->stats();
      recovery_gate_.observe(state.session,state.recovery);
      if (!recovery_gate_.latched) {
        response->success=false; response->message="No recovery latch is active"; return;
      }
      if (!state.error.empty() || state.session!=last_input_session_ ||
          !input_healthy_since_mono_ || monotonic_ns()-input_healthy_since_mono_<state.recovery.stable_window_ns ||
          !recovery_gate_.ready(monotonic_ns(),last_valid_input_mono_,max_age_,state.session,
                                state.operational,state.wc_state==2,state.recovery)) {
        response->success=false;
        response->message="Cannot resume: require stable OP, complete WKC and fresh valid samples";
        return;
      }
      recovery_gate_.latched=false;
      lowpass_.reset();
      response->success=true;
      response->message="Wrench output released; no robot/control/zero services were called";
      RCLCPP_WARN(get_logger(),"Operator released recovered force output; robot control remains separately managed");
    });
  RCLCPP_INFO(get_logger(),"ROS bridge only: %s -> %s; best_effort, keep_last(1)",path.c_str(),topic.c_str());
  RCLCPP_INFO(get_logger(),"First-order low-pass %s, cutoff=%g Hz, reset gap=%g s; unfiltered -> %s",
    lowpass_enabled_ ? "enabled" : "disabled",lowpass_cutoff_hz_,lowpass_reset_gap_sec_,raw_topic.c_str());
  RCLCPP_WARN(get_logger(),"Timestamp is host PDO receive time, not sensor sampling time. "
    "Start kl6e_pdo_acquirer separately. Stop other publishers of the same wrench topic.");
}

void Publisher::publish_pending() {
  Sample sample, latest;
  size_t count=0;
  while (count<1024 && source_->pop(sample)) { latest=sample; ++count; }
  const auto state=source_->stats();
  const auto gate_was_latched=recovery_gate_.latched;
  recovery_gate_.observe(state.session,state.recovery);
  if ((!gate_was_latched && recovery_gate_.latched) ||
      (last_input_session_ && state.session!=last_input_session_)) input_healthy_since_mono_=0;
  if (state.recovery.available && state.recovery.runtime_timeout_ns>0 && last_valid_input_mono_ &&
      monotonic_ns()-last_valid_input_mono_>=state.recovery.runtime_timeout_ns) {
    recovery_gate_.latched=true;
    input_healthy_since_mono_=0;
  }
  if (!state.error.empty()) return;  // Stay alive so a restarted acquirer can recover.
  if (!count) return;
  skipped_+=count-1;  // Never burst-publish delayed historical values.
  auto stamp_now=now().nanoseconds();
  auto age=monotonic_ns()-latest.received_mono_ns;
  if (age<0 || age>max_age_*ns_per_s || latest.stamp_ns<=0 ||
      stamp_now-latest.stamp_ns>max_age_*ns_per_s || latest.stamp_ns-stamp_now>50000000LL) {
    ++stale_; return;
  }
  if (!state.operational || !valid_measurement(true,state.wc_state==2,latest.values) ||
      latest.stamp_ns<=last_stamp_) { input_healthy_since_mono_=0; ++invalid_; return; }
  last_valid_input_mono_=latest.received_mono_ns;
  last_input_session_=state.session;
  if (!input_healthy_since_mono_) input_healthy_since_mono_=monotonic_ns();
  if (recovery_gate_.latched) { ++withheld_; return; }
  std::array<double,6> values;
  if (lowpass_enabled_) {
    if (state.session!=last_session_) lowpass_.reset();
    try { values=lowpass_.update(latest.values,latest.received_mono_ns); }
    catch (const std::invalid_argument&) { ++invalid_; return; }
  } else {
    for (size_t i=0;i<values.size();++i) values[i]=latest.values[i];
  }
  geometry_msgs::msg::WrenchStamped msg;
  msg.header.frame_id=frame_;
  msg.header.stamp=rclcpp::Time(latest.stamp_ns,RCL_SYSTEM_TIME);
  msg.wrench.force.x=latest.values[0]; msg.wrench.force.y=latest.values[1]; msg.wrench.force.z=latest.values[2];
  msg.wrench.torque.x=latest.values[3]; msg.wrench.torque.y=latest.values[4]; msg.wrench.torque.z=latest.values[5];
  raw_output_->publish(msg);
  msg.wrench.force.x=values[0]; msg.wrench.force.y=values[1]; msg.wrench.force.z=values[2];
  msg.wrench.torque.x=values[3]; msg.wrench.torque.y=values[4]; msg.wrench.torque.z=values[5];
  output_->publish(msg);
  last_session_=state.session;
  last_stamp_=latest.stamp_ns;
  last_sample_mono_=latest.received_mono_ns;
  ++published_;
}

void Publisher::publish_diagnostics() {
  const auto s=source_->stats();
  recovery_gate_.observe(s.session,s.recovery);
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp=now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name="KL6E PDO acquisition";
  status.hardware_id="KL6E via local IPC";
  status.level=!s.error.empty() ? status.ERROR : (s.operational && s.wc_state==2 ? status.OK : status.WARN);
  status.message=!s.error.empty() ? s.error : (s.operational && s.wc_state==2 ? "OP, complete working counter" : "Waiting for OP/complete working counter");
  auto add=[&status](const std::string& key,const auto& value) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key=key; kv.value=std::to_string(value); status.values.push_back(std::move(kv));
  };
  auto mono=monotonic_ns();
  const auto age=[mono](int64_t stamp) { return stamp ? (mono-stamp)/double(ns_per_s) : -1.; };
  if (age(s.ipc_last_mono_ns)>.5 || !s.ipc_last_mono_ns) {
    status.level=status.WARN; status.message="Waiting for acquisition IPC heartbeat";
  } else if (!s.operational) {
    status.level=status.WARN; status.message="Slave is not OP; no valid force samples";
  } else if (s.wc_state!=2) {
    status.level=status.WARN; status.message="Incomplete working counter; no valid force samples";
  } else if (recovery_gate_.latched) {
    status.level=status.WARN;
    status.message="Force output latched after runtime fault; await stable recovery and manual resume_after_recovery";
  } else if (age(last_sample_mono_)>.5 || !last_sample_mono_) {
    status.level=status.WARN; status.message="Waiting for fresh acquisition frames; no repeated output";
  } else if (s.values_changed_mono_ns && age(s.values_changed_mono_ns)>3. &&
      s.device_time_changed_mono_ns && age(s.device_time_changed_mono_ns)>3.) {
    status.level=status.WARN;
    status.message="Suspected device-data stall: six axes and raw systemTime unchanged >3s";
  }
  if (!s.error.empty()) { status.level=status.ERROR; status.message=s.error; }
  if (s.error.empty() && s.recovery.available && s.recovery.phase==static_cast<uint32_t>(RecoveryPhase::Exhausted)) {
    status.level=status.ERROR;
    status.message="Recovery attempt budget exhausted; force output remains latched";
  }
  add("acquisition_session",s.session); add("sample_sequence",s.sample_sequence);
  add("ipc_sent",s.ipc_sent); add("ipc_drops",s.ipc_drops);
  add("ipc_received",s.ipc_received); add("ipc_invalid",s.ipc_invalid);
  add("sequence_gaps",s.sequence_gaps); add("ipc_age_sec",age(s.ipc_last_mono_ns));
  add("last_sample_age_sec",age(last_sample_mono_));
  add("six_axes_unchanged_sec",age(s.values_changed_mono_ns));
  add("device_time_unchanged_sec",age(s.device_time_changed_mono_ns));
  add("publish_hz",(published_-last_published_)*double(ns_per_s)/(mono-diagnostic_mono_));
  diagnostic_mono_=mono; last_published_=published_;
  add("published",published_); add("invalid_bus_cycles",s.invalid_cycles);
  add("bus_cycles",s.cycles); add("missed_bus_slots",s.missed_slots);
  add("max_cycle_lateness_us",s.max_lateness_ns/1000.);
  add("queued",s.queued); add("queue_drops",s.queue_drops);
  add("publication_skips",skipped_); add("stale_samples",stale_); add("invalid_samples",invalid_);
  add("nonfinite_samples",s.nonfinite); add("AL_state",s.al_state);
  add("lowpass_enabled",lowpass_enabled_); add("lowpass_cutoff_hz",lowpass_cutoff_hz_);
  add("lowpass_reset_gap_sec",lowpass_reset_gap_sec_);
  add("lowpass_alpha",lowpass_.alpha()); add("lowpass_gap_resets",lowpass_.gap_resets());
  add("working_counter",s.working_counter); add("WC_state",s.wc_state);
  add("systemStatus_raw",s.system_status); add("systemTime_raw",s.system_time);
  const auto& r=s.recovery;
  add("recovery_available",r.available); add("recovery_phase",r.phase);
  add("recovery_reason",r.reason); add("runtime_fault_epoch",r.fault_epoch);
  add("recovery_attempts",r.attempts); add("recovery_attempt_limit",r.attempt_limit);
  add("last_reset_result",r.last_reset_result);
  add("last_valid_acquisition_age_sec",age(r.last_valid_mono_ns));
  add("runtime_fault_age_sec",age(r.fault_since_mono_ns));
  add("healthy_for_sec",age(r.healthy_since_mono_ns));
  add("next_recovery_retry_sec",r.next_retry_mono_ns ? std::max(0.,(r.next_retry_mono_ns-mono)/double(ns_per_s)) : -1.);
  add("last_fault_al_error",r.last_fault_al_error); add("last_fault_master_error",r.last_fault_master_error);
  add("fault_flags_age_sec",age(r.flags_mono_ns)); add("recovery_event_drops",r.event_drops);
  add("recovery_output_latched",recovery_gate_.latched); add("recovery_withheld_samples",withheld_);
  add("recovery_input_healthy_sec",age(input_healthy_since_mono_));
  for (const auto& entry : {std::make_pair("recovery_phase_name",recovery_phase_name(r.phase)),
                           std::make_pair("recovery_reason_name",fault_reason_name(r.reason))}) {
    diagnostic_msgs::msg::KeyValue kv; kv.key=entry.first; kv.value=entry.second;
    status.values.push_back(std::move(kv));
  }
  const auto& t=s.timing;
  add("timing_available",t.available); add("timing_age_sec",age(t.snapshot_mono_ns));
  add("bus_cycle_us",t.cycle_us); add("scheduler_policy",t.scheduler_policy);
  add("rt_priority",t.rt_priority); add("pinned_cpu",t.pinned_cpu);
  add("memory_locked",t.memory_locked); add("dc_enabled",t.dc_enabled);
  add("last_cycle_lateness_us",t.last_lateness_ns/1000.);
  add("late_over_period",t.late_over_period);
  add("last_send_interval_us",t.last_send_interval_ns/1000.);
  add("max_send_interval_us",t.max_send_interval_ns/1000.);
  add("long_send_intervals",t.long_send_intervals);
  add("last_cycle_work_us",t.last_cycle_work_ns/1000.);
  add("max_cycle_work_us",t.max_cycle_work_ns/1000.);
  const char* bins[]={"wake_0_50us","wake_50_100us","wake_100_250us","wake_250_500us",
                      "wake_500_1000us","wake_1000_2000us","wake_2000_5000us","wake_over_5000us"};
  for (size_t i=0;i<t.wakeup_histogram.size();++i) add(bins[i],t.wakeup_histogram[i]);
  add("dc_sync_difference_ns",t.dc_sync_difference_ns);
  add("max_dc_sync_difference_ns",t.max_dc_sync_difference_ns);
  add("dc_monitor_age_sec",age(t.dc_monitor_last_good_mono_ns));
  add("dc_monitor_samples",t.dc_monitor_samples); add("dc_monitor_errors",t.dc_monitor_errors);
  add("host_clock_offset_change_ns",t.host_clock_offset_change_ns);
  add("max_abs_host_clock_offset_change_ns",t.max_abs_host_clock_offset_change_ns);
  diagnostic_msgs::msg::KeyValue stamp_source;
  stamp_source.key="timestamp_source"; stamp_source.value="host_pdo_receive";
  status.values.push_back(stamp_source);
  msg.status.push_back(std::move(status));
  diagnostics_->publish(msg);
}
}  // namespace kl6e_pdo
