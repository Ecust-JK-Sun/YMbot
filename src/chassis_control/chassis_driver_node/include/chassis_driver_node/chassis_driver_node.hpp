#pragma once

#include <chrono>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include <netinet/in.h>

namespace ymrobot
{
class ChassisDriverNode : public rclcpp::Node
{
public:
    ChassisDriverNode();
    ~ChassisDriverNode() override;

private:
    using Clock = std::chrono::steady_clock;

    void ReceiveVelocity(const geometry_msgs::msg::Twist &msg);
    void Update();
    void UpdateConnection(Clock::time_point now);
    void FinishConnection();
    void Disconnect(const char *reason);
    void UpdateVelocity(Clock::time_point now);
    bool SendVelocity(double linear, double angular) const;

    sockaddr_in server_address_{};
    std::string command_topic_;
    int socket_ = -1;
    bool connected_ = false;
    Clock::time_point connect_deadline_{};
    Clock::time_point retry_after_{};

    double linear_ = 0.0;
    double angular_ = 0.0;
    Clock::time_point command_time_{};
    Clock::duration command_timeout_{};
    bool stop_pending_ = false;
    bool moving_ = false;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr connected_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace ymrobot
