#include "chassis_driver_node.hpp"

#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

namespace ymrobot
{
ChassisDriverNode::ChassisDriverNode() : Node("chassis_driver_node")
{
    const auto address = declare_parameter<std::string>("server_address", "192.168.10.10");
    const auto port = declare_parameter<int>("server_port", 31001);
    const auto topic = declare_parameter<std::string>("key_vel_move_base_topic", "/key_cmd_vel");
    const auto timeout = declare_parameter<double>("command_timeout_sec", 0.3);

    server_address_.sin_family = AF_INET;
    if (inet_pton(AF_INET, address.c_str(), &server_address_.sin_addr) != 1 ||
        port < 1 || port > 65535)
    {
        throw std::invalid_argument("Invalid chassis TCP address or port");
    }
    if (!std::isfinite(timeout) || timeout < 0.05 || timeout > 5.0)
    {
        throw std::invalid_argument("command_timeout_sec must be between 0.05 and 5 seconds");
    }
    server_address_.sin_port = htons(static_cast<uint16_t>(port));
    command_topic_ = rclcpp::expand_topic_or_service_name(topic, get_name(), get_namespace());
    command_timeout_ = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(timeout));

    connected_pub_ = create_publisher<std_msgs::msg::Bool>("~/connected", 1);
    timer_ = create_wall_timer(50ms, [this] { Update(); });
    RCLCPP_INFO(get_logger(), "Chassis TCP endpoint %s:%d", address.c_str(), static_cast<int>(port));
}

ChassisDriverNode::~ChassisDriverNode()
{
    if (connected_)
    {
        SendVelocity(0.0, 0.0);
    }
    if (socket_ >= 0)
    {
        close(socket_);
    }
}

void ChassisDriverNode::ReceiveVelocity(const geometry_msgs::msg::Twist &msg)
{
    if (!connected_)
    {
        return;
    }

    linear_ = msg.linear.x;
    angular_ = msg.angular.z;
    if (!std::isfinite(linear_) || !std::isfinite(angular_))
    {
        linear_ = 0.0;
        angular_ = 0.0;
    }
    if (linear_ == 0.0 && angular_ == 0.0)
    {
        stop_pending_ = true;
    }
    command_time_ = Clock::now();
}

void ChassisDriverNode::Update()
{
    const auto now = Clock::now();
    if (connected_)
    {
        UpdateVelocity(now);
    }
    else
    {
        UpdateConnection(now);
    }

    std_msgs::msg::Bool status;
    status.data = connected_;
    connected_pub_->publish(status);
}

void ChassisDriverNode::UpdateConnection(Clock::time_point now)
{
    if (socket_ < 0)
    {
        if (now < retry_after_)
        {
            return;
        }

        socket_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (socket_ < 0)
        {
            Disconnect("socket creation failed");
            return;
        }

        const int no_delay = 1;
        const int tcp_timeout_ms = 1000;
        if (setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay)) != 0 ||
            setsockopt(socket_, IPPROTO_TCP, TCP_USER_TIMEOUT,
                &tcp_timeout_ms, sizeof(tcp_timeout_ms)) != 0)
        {
            Disconnect("could not configure the socket");
            return;
        }

        connect_deadline_ = now + 500ms;
        if (connect(socket_, reinterpret_cast<const sockaddr *>(&server_address_),
            sizeof(server_address_)) == 0)
        {
            FinishConnection();
        }
        else if (errno != EINPROGRESS)
        {
            Disconnect("connect failed");
        }
        return;
    }

    pollfd pending{socket_, POLLOUT, 0};
    const auto ready = poll(&pending, 1, 0);
    if (ready > 0)
    {
        int error = 0;
        socklen_t size = sizeof(error);
        if (getsockopt(socket_, SOL_SOCKET, SO_ERROR, &error, &size) == 0 && error == 0 &&
            (pending.revents & POLLOUT) && !(pending.revents & (POLLERR | POLLHUP | POLLNVAL)))
        {
            FinishConnection();
        }
        else
        {
            Disconnect("connect failed");
        }
    }
    else if (now >= connect_deadline_)
    {
        Disconnect("connect timed out");
    }
}

void ChassisDriverNode::FinishConnection()
{
    // Establish a stationary command before allowing new velocity messages.
    if (!SendVelocity(0.0, 0.0))
    {
        Disconnect("initial stop send failed");
        return;
    }

    connected_ = true;
    velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        command_topic_, 1, [this](const geometry_msgs::msg::Twist &msg) { ReceiveVelocity(msg); });
    RCLCPP_INFO(get_logger(), "Chassis TCP connected");
}

void ChassisDriverNode::Disconnect(const char *reason)
{
    if (socket_ >= 0)
    {
        close(socket_);
        socket_ = -1;
    }

    connected_ = false;
    velocity_sub_.reset();
    moving_ = false;
    stop_pending_ = false;
    command_time_ = {};
    linear_ = 0.0;
    angular_ = 0.0;
    retry_after_ = Clock::now() + 1s;
    RCLCPP_WARN(get_logger(), "Chassis TCP disconnected: %s", reason);
}

void ChassisDriverNode::UpdateVelocity(Clock::time_point now)
{
    // Consume any replies without treating their undocumented content as chassis feedback.
    char reply[4096];
    const auto received = recv(socket_, reply, sizeof(reply), MSG_DONTWAIT);
    if (received == 0 || (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR))
    {
        Disconnect("connection closed or read failed");
        return;
    }

    const bool expired = now - command_time_ >= command_timeout_;
    if (stop_pending_ || (moving_ && expired))
    {
        stop_pending_ = false;
        moving_ = false;
        if (!SendVelocity(0.0, 0.0))
        {
            Disconnect("stop send failed");
        }
        return;
    }

    if (!expired && (linear_ != 0.0 || angular_ != 0.0))
    {
        if (!SendVelocity(linear_, angular_))
        {
            Disconnect("velocity send failed");
            return;
        }
        moving_ = true;
    }
}

bool ChassisDriverNode::SendVelocity(double linear, double angular) const
{
    const auto message = "/api/joy_control?angular_velocity=" + std::to_string(angular) +
        "&linear_velocity=" + std::to_string(linear);
    // Preserve the existing wire format. Never append a new command after a partial send.
    return send(socket_, message.data(), message.size(), MSG_NOSIGNAL) ==
           static_cast<ssize_t>(message.size());
}
}  // namespace ymrobot

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try
    {
        rclcpp::spin(std::make_shared<ymrobot::ChassisDriverNode>());
    }
    catch (const std::exception &error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("chassis_driver_node"), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
