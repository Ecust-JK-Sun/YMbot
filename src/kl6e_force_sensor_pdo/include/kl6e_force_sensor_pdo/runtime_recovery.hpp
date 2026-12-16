#pragma once

#include "kl6e_force_sensor_pdo/pdo_core.hpp"

namespace kl6e_pdo {
inline const char* recovery_phase_name(uint32_t phase) {
  switch (static_cast<RecoveryPhase>(phase)) {
    case RecoveryPhase::Starting: return "starting";
    case RecoveryPhase::Running: return "running";
    case RecoveryPhase::Degraded: return "degraded";
    case RecoveryPhase::Fault: return "fault_latched";
    case RecoveryPhase::Retrying: return "retry_wait";
    case RecoveryPhase::Stabilizing: return "stabilizing";
    case RecoveryPhase::Recovered: return "recovered";
    case RecoveryPhase::Exhausted: return "retry_exhausted";
  }
  return "unknown";
}
inline const char* fault_reason_name(uint32_t reason) {
  switch (static_cast<FaultReason>(reason)) {
    case FaultReason::None: return "none";
    case FaultReason::NotOperational: return "slave_not_op";
    case FaultReason::IncompleteCounter: return "incomplete_wkc";
    case FaultReason::NoValidSamples: return "no_valid_samples";
  }
  return "unknown";
}

// Pure monotonic-time policy. No EtherCAT, ROS, filesystem or robot actions.
class RuntimeRecovery {
  int64_t timeout_, retry_, stable_, bad_since_=-1;
  bool ever_valid_=false, fault_active_=false;
  void phase(RecoveryPhase next) {
    if (values.phase!=static_cast<uint32_t>(next)) {
      values.phase=static_cast<uint32_t>(next); ++values.transition_count;
    }
  }
public:
  RecoveryStats values;
  explicit RuntimeRecovery(const Options& options) {
    options.validate();
    timeout_=int64_t(options.runtime_timeout_sec*ns_per_s);
    retry_=int64_t(options.recovery_retry_sec*ns_per_s);
    stable_=int64_t(options.recovery_stable_sec*ns_per_s);
    values.available=1; values.attempt_limit=options.recovery_attempts;
    values.stable_window_ns=stable_;
    values.runtime_timeout_ns=timeout_;
  }

  // True requests exactly one reset attempt. Attempts are never replenished
  // during this acquisition session, even after a successful recovery.
  bool observe(int64_t now, bool operational, bool complete, bool new_valid_sample) {
    const bool cycle_ok=operational && complete;
    const auto previous_valid=values.last_valid_mono_ns;
    const bool previous_stale=ever_valid_ && now-previous_valid>=timeout_;
    if (new_valid_sample && cycle_ok) {
      values.last_valid_mono_ns=now;
      if (!ever_valid_) {
        ever_valid_=true; values.healthy_since_mono_ns=now;
      }
    }
    if (!ever_valid_) return false;  // Initial startup timeout remains separate.
    if (!cycle_ok) {
      if (bad_since_<0) bad_since_=now;
    } else bad_since_=-1;
    const bool fresh=now-values.last_valid_mono_ns<timeout_;
    const bool sustained=(bad_since_>=0 && now-bad_since_>=timeout_) || !fresh || previous_stale;
    if (!fault_active_ && sustained) {
      fault_active_=true; ++values.fault_epoch;
      values.fault_since_mono_ns=bad_since_>=0 ? bad_since_ : previous_valid;
      values.reason=static_cast<uint32_t>(!operational ? FaultReason::NotOperational :
        !complete ? FaultReason::IncompleteCounter : FaultReason::NoValidSamples);
      values.healthy_since_mono_ns=0;
      values.next_retry_mono_ns=values.attempts<values.attempt_limit ? now+retry_ : 0;
      phase(values.attempt_limit && values.attempts>=values.attempt_limit ?
        RecoveryPhase::Exhausted : RecoveryPhase::Fault);
    }
    if (cycle_ok && fresh) {
      if (!values.healthy_since_mono_ns) values.healthy_since_mono_ns=now;
      if (fault_active_) {
        if (now-values.healthy_since_mono_ns>=stable_) {
          fault_active_=false; values.next_retry_mono_ns=0;
          phase(RecoveryPhase::Recovered);
        } else phase(RecoveryPhase::Stabilizing);
      } else phase(values.fault_epoch ? RecoveryPhase::Recovered : RecoveryPhase::Running);
      // After recovery retain the fault epoch for downstream manual release.
      return false;
    }
    values.healthy_since_mono_ns=0;
    if (!fault_active_) { phase(RecoveryPhase::Degraded); return false; }
    if (!values.attempt_limit) { phase(RecoveryPhase::Fault); return false; }
    if (now<values.next_retry_mono_ns) {
      if (values.attempts<values.attempt_limit) phase(RecoveryPhase::Retrying);
      return false;
    }
    if (values.attempts>=values.attempt_limit) {
      values.next_retry_mono_ns=0; phase(RecoveryPhase::Exhausted); return false;
    }
    ++values.attempts;
    values.next_retry_mono_ns=now+retry_;
    phase(RecoveryPhase::Retrying);
    return true;
  }
};

// Independent ROS output latch. Fault counters survive dropped IPC heartbeats;
// a new session also requires confirmation once a v3 acquisition was observed.
class RecoveryGate {
  uint64_t session_=0, fault_epoch_=0;
  bool observed_=false;
public:
  bool latched=false;
  void observe(uint64_t session, const RecoveryStats& state) {
    if (!state.available) {
      if (observed_) latched=true;  // Do not silently downgrade recovery protection.
      return;
    }
    if ((!observed_ && state.fault_epoch) ||
        (observed_ && (session!=session_ || state.fault_epoch!=fault_epoch_))) latched=true;
    observed_=true; session_=session; fault_epoch_=state.fault_epoch;
  }
  bool ready(int64_t now, int64_t last_input, double max_age, uint64_t session,
             bool operational, bool complete, const RecoveryStats& state) const {
    const auto p=static_cast<RecoveryPhase>(state.phase);
    return state.available && session==session_ && state.fault_epoch==fault_epoch_ &&
      state.stable_window_ns>0 && state.runtime_timeout_ns>0 &&
      operational && complete && last_input>0 && now>=last_input &&
      now-last_input<=int64_t(max_age*ns_per_s) && state.healthy_since_mono_ns>0 &&
      now-state.healthy_since_mono_ns>=state.stable_window_ns &&
      (p==RecoveryPhase::Running || p==RecoveryPhase::Recovered);
  }
};
}  // namespace kl6e_pdo
