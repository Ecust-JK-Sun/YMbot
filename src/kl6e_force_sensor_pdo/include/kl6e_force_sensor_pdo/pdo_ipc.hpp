#pragma once

#include "kl6e_force_sensor_pdo/pdo_core.hpp"

namespace kl6e_pdo {
constexpr const char* default_socket_path="/tmp/kl6e_pdo.sock";

// Local, nonblocking, lossy transport. Neither endpoint calls ROS or EtherCAT.
class Sender {
public:
  explicit Sender(const std::string& path);
  ~Sender();
  Sender(const Sender&)=delete;
  Sender& operator=(const Sender&)=delete;
  bool send(const Sample* sample, const Stats& state);
  uint64_t sent() const { return sent_; }
  uint64_t drops() const { return drops_; }
private:
  int fd_=-1;
  std::string path_;
  uint64_t session_=0, sent_=0, drops_=0;
};

std::unique_ptr<Source> make_receiver(const std::string& path);
}  // namespace kl6e_pdo
