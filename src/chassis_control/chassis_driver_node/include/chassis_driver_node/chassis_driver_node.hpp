#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <thread_safe_queue.hpp>

namespace ymrobot
{
class ChassisDriverNode : public rclcpp::Node
{
public:
    ChassisDriverNode();
    ~ChassisDriverNode();

private:
    void Init();

    void InitParams();
    void CreateSubAndPub();

    bool InitTcpClient();
    void CloseTcpClient();

    void ChassisTaskProcessThread();

    void KeyControlSubCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    bool SendTcpMessage(const std::string &msg);
    bool DrainTcpRecv();

    void AddTaskMessages(const std::string &msg);
    void InvokeKeyControl(const double &vel, const double &angle);

private:
    std::atomic_bool running_{true};

    std::thread chassis_task_process_thread_;

    std::mutex tcp_socket_mutex_;
    int tcp_socket_fd_{-1};

    std::mutex latest_cmd_mutex_;
    std::string latest_cmd_;
    bool has_latest_cmd_{false};
    std::chrono::steady_clock::time_point latest_cmd_time_{};

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr key_vel_control_sub_{};

    std::string server_address_;
    int server_port_{31001};
    double command_timeout_sec_{0.5};
    std::string key_vel_move_base_topic_;
};
}  // namespace ymrobot
