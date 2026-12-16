#pragma once

#include "kl6e_force_sensor_pdo/pdo_core.hpp"
#include "kl6e_force_sensor_pdo/lowpass.hpp"
#include "kl6e_force_sensor_pdo/runtime_recovery.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace kl6e_pdo {
class Publisher : public rclcpp::Node {
public:
  explicit Publisher(const rclcpp::NodeOptions& options = rclcpp::NodeOptions(),
                     std::unique_ptr<Source> source = nullptr);
  bool failed() const { return failed_; }
private:
  void publish_pending();
  void publish_diagnostics();
  std::unique_ptr<Source> source_;
  std::string frame_;
  double max_age_;
  bool lowpass_enabled_=true;
  double lowpass_cutoff_hz_=1., lowpass_reset_gap_sec_=.5;
  WrenchLowPass lowpass_;
  RecoveryGate recovery_gate_;
  int64_t last_valid_input_mono_=0;
  int64_t input_healthy_since_mono_=0;
  uint64_t last_input_session_=0, withheld_=0;
  uint64_t last_session_=0;
  uint64_t published_ = 0, stale_ = 0, skipped_ = 0, invalid_ = 0, last_published_ = 0;
  int64_t last_stamp_ = 0, diagnostic_mono_ = 0, last_sample_mono_ = 0;
  bool failed_ = false;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr output_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr raw_output_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr publish_timer_, diagnostic_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_service_;
};
}  // namespace kl6e_pdo
