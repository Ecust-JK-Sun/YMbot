#include <chassis_driver_node.hpp>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <netinet/tcp.h>

namespace ymrobot
{
namespace {
const std::string kStop =
    "/api/joy_control?angular_velocity=0.000000&linear_velocity=0.000000\n";
constexpr int kConnectTimeoutMs = 200;
constexpr int kSendTimeoutMs = 100;
}

ChassisDriverNode::ChassisDriverNode() : Node("chassis_driver_node") { Init(); }

ChassisDriverNode::~ChassisDriverNode()
{
    running_ = false;
    if (chassis_task_process_thread_.joinable()) chassis_task_process_thread_.join();
    // Best effort only: a disconnected chassis must enforce its own timeout.
    // SendTcpMessage is bounded and is also usable after rclcpp shutdown.
    SendTcpMessage(kStop);
    CloseTcpClient();
}

void ChassisDriverNode::Init()
{
    InitParams();
    CreateSubAndPub();
    InvokeKeyControl(0.0, 0.0);
    chassis_task_process_thread_ = std::thread(&ChassisDriverNode::ChassisTaskProcessThread, this);
}

void ChassisDriverNode::InitParams()
{
    declare_parameter("server_address", "192.168.10.10");
    declare_parameter("server_port", 31001);
    declare_parameter("key_vel_move_base_topic", "/key_cmd_vel");
    declare_parameter("command_timeout_sec", 0.5);
    server_address_ = get_parameter("server_address").as_string();
    server_port_ = get_parameter("server_port").as_int();
    key_vel_move_base_topic_ = get_parameter("key_vel_move_base_topic").as_string();
    command_timeout_sec_ = get_parameter("command_timeout_sec").as_double();
    if (!std::isfinite(command_timeout_sec_) || command_timeout_sec_ <= 0.0 || command_timeout_sec_ > 1.0)
        command_timeout_sec_ = 0.5;
}

void ChassisDriverNode::CreateSubAndPub()
{
    key_vel_control_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        key_vel_move_base_topic_, 1,
        std::bind(&ChassisDriverNode::KeyControlSubCallback, this, std::placeholders::_1));
}

bool ChassisDriverNode::InitTcpClient()
{
    const int fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    const int enabled = 1, user_timeout = 500, send_buffer = 4096;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));
    setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout, sizeof(user_timeout));
    setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(server_port_);
    if (inet_pton(AF_INET, server_address_.c_str(), &address.sin_addr) != 1) {
        close(fd);
        return false;
    }
    int result = connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address));
    if (result < 0 && errno == EINPROGRESS) {
        pollfd poll_fd{fd, POLLOUT, 0};
        result = poll(&poll_fd, 1, kConnectTimeoutMs);
        int error = 0;
        socklen_t len = sizeof(error);
        if (result > 0 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &len) == 0 && error == 0)
            result = 0;
        else result = -1;
    }
    if (result != 0) {
        close(fd);
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(tcp_socket_mutex_);
        if (tcp_socket_fd_ >= 0) close(tcp_socket_fd_);
        tcp_socket_fd_ = fd;
    }
    // Do not replay a command captured before reconnect, even if its sender
    // continues publishing. Every connection starts with a zero packet.
    InvokeKeyControl(0.0, 0.0);
    if (!SendTcpMessage(kStop)) return false;
    RCLCPP_INFO(get_logger(), "TCP connected; old commands discarded: %s:%d",
                server_address_.c_str(), server_port_);
    return true;
}

void ChassisDriverNode::CloseTcpClient()
{
    std::lock_guard<std::mutex> lock(tcp_socket_mutex_);
    if (tcp_socket_fd_ >= 0) {
        shutdown(tcp_socket_fd_, SHUT_RDWR);
        close(tcp_socket_fd_);
        tcp_socket_fd_ = -1;
    }
}

void ChassisDriverNode::ChassisTaskProcessThread()
{
    while (running_ && rclcpp::ok()) {
        bool connected;
        {
            std::lock_guard<std::mutex> lock(tcp_socket_mutex_);
            connected = tcp_socket_fd_ >= 0;
        }
        if (!connected) {
            InitTcpClient();
        } else {
            std::string message = kStop;
            {
                std::lock_guard<std::mutex> lock(latest_cmd_mutex_);
                if (has_latest_cmd_ && std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - latest_cmd_time_).count() <= command_timeout_sec_)
                    message = latest_cmd_;
            }
            // No reconnect/retry here: the next cycle re-reads the latest
            // command after checking its age. A failed packet is discarded.
            SendTcpMessage(message);
            DrainTcpRecv();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

bool ChassisDriverNode::SendTcpMessage(const std::string& message)
{
    std::lock_guard<std::mutex> lock(tcp_socket_mutex_);
    if (tcp_socket_fd_ < 0 || message.empty()) return false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kSendTimeoutMs);
    size_t sent = 0;
    while (sent < message.size() && std::chrono::steady_clock::now() < deadline) {
        const auto count = send(tcp_socket_fd_, message.data()+sent,
                                message.size()-sent, MSG_NOSIGNAL | MSG_DONTWAIT);
        if (count > 0) { sent += static_cast<size_t>(count); continue; }
        if (count < 0 && errno == EINTR) continue;
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            pollfd poll_fd{tcp_socket_fd_, POLLOUT, 0};
            poll(&poll_fd, 1, 10);
            continue;
        }
        break;
    }
    if (sent == message.size()) return true;
    shutdown(tcp_socket_fd_, SHUT_RDWR);
    close(tcp_socket_fd_);
    tcp_socket_fd_ = -1;
    RCLCPP_WARN(get_logger(), "TCP send failed/timed out; command discarded");
    return false;
}

bool ChassisDriverNode::DrainTcpRecv()
{
    std::lock_guard<std::mutex> lock(tcp_socket_mutex_);
    if (tcp_socket_fd_ < 0) return false;
    char buffer[4096];
    // Bound draining so a chatty server cannot starve the command watchdog.
    for (int i = 0; i < 8; ++i) {
        const auto count = recv(tcp_socket_fd_, buffer, sizeof(buffer), MSG_DONTWAIT);
        if (count > 0) continue;
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return true;
        if (count < 0 && errno == EINTR) continue;
        shutdown(tcp_socket_fd_, SHUT_RDWR);
        close(tcp_socket_fd_);
        tcp_socket_fd_ = -1;
        return false;
    }
    return true;
}

void ChassisDriverNode::AddTaskMessages(const std::string& message)
{
    std::lock_guard<std::mutex> lock(latest_cmd_mutex_);
    latest_cmd_ = message;
    has_latest_cmd_ = true;
    latest_cmd_time_ = std::chrono::steady_clock::now();
}

void ChassisDriverNode::InvokeKeyControl(const double& velocity, const double& angle)
{
    if (!std::isfinite(velocity) || !std::isfinite(angle)) {
        RCLCPP_ERROR(get_logger(), "Non-finite velocity rejected; sending zero");
        AddTaskMessages(kStop);
        return;
    }
    AddTaskMessages("/api/joy_control?angular_velocity=" + std::to_string(angle) +
                    "&linear_velocity=" + std::to_string(velocity) + "\n");
}

void ChassisDriverNode::KeyControlSubCallback(const geometry_msgs::msg::Twist::SharedPtr message)
{
    InvokeKeyControl(message->linear.x, message->angular.z);
}
}  // namespace ymrobot

int main(int argc, char** argv)
{
    signal(SIGPIPE, SIG_IGN);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ymrobot::ChassisDriverNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
