#pragma once

#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>

namespace ros
{
namespace detail
{
inline std::shared_ptr<rclcpp::Node>& global_node()
{
    static std::shared_ptr<rclcpp::Node> node;
    return node;
}

inline std::string param_name(std::string name)
{
    std::replace(name.begin(), name.end(), '/', '.');
    while (!name.empty() && name.front() == '.') {
        name.erase(name.begin());
    }
    return name;
}

inline void log_printf(rclcpp::Logger logger, rclcpp::Logger::Level level, const char* fmt, ...)
{
    char buffer[2048];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    switch (level) {
        case rclcpp::Logger::Level::Debug:
            RCLCPP_DEBUG(logger, "%s", buffer);
            break;
        case rclcpp::Logger::Level::Info:
            RCLCPP_INFO(logger, "%s", buffer);
            break;
        case rclcpp::Logger::Level::Warn:
            RCLCPP_WARN(logger, "%s", buffer);
            break;
        case rclcpp::Logger::Level::Error:
            RCLCPP_ERROR(logger, "%s", buffer);
            break;
        case rclcpp::Logger::Level::Fatal:
            RCLCPP_FATAL(logger, "%s", buffer);
            break;
        default:
            RCLCPP_INFO(logger, "%s", buffer);
            break;
    }
}
}  // namespace detail

inline rclcpp::Logger logger()
{
    return detail::global_node() ? detail::global_node()->get_logger() : rclcpp::get_logger("ros1_compat");
}

inline void init(int argc, char** argv, const std::string& node_name)
{
    rclcpp::init(argc, argv);
    detail::global_node() = std::make_shared<rclcpp::Node>(
        node_name,
        rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true));
}

inline bool ok()
{
    return rclcpp::ok();
}

inline void spinOnce()
{
    if (detail::global_node()) {
        rclcpp::spin_some(detail::global_node());
    }
}

inline void waitForShutdown()
{
    if (detail::global_node()) {
        rclcpp::spin(detail::global_node());
    }
}

inline void shutdown()
{
    rclcpp::shutdown();
}

class Duration;

class Time
{
public:
    Time() : time_(0, 0, RCL_ROS_TIME) {}
    explicit Time(const rclcpp::Time& time) : time_(time) {}
    explicit Time(const builtin_interfaces::msg::Time& time) : time_(time) {}

    static Time now()
    {
        if (detail::global_node()) {
            return Time(detail::global_node()->now());
        }
        return Time(rclcpp::Clock(RCL_ROS_TIME).now());
    }

    double toSec() const { return time_.seconds(); }
    operator builtin_interfaces::msg::Time() const { return time_; }
    const rclcpp::Time& rcl() const { return time_; }

private:
    rclcpp::Time time_;
};

class Duration
{
public:
    explicit Duration(double seconds)
        : duration_(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(seconds)))
    {
    }
    explicit Duration(const rclcpp::Duration& duration) : duration_(duration) {}
    double toSec() const { return duration_.seconds(); }
    void sleep() const { rclcpp::sleep_for(duration_.to_chrono<std::chrono::nanoseconds>()); }

private:
    rclcpp::Duration duration_;
};

inline Duration operator-(const Time& lhs, const Time& rhs)
{
    return Duration(lhs.rcl() - rhs.rcl());
}

class Rate
{
public:
    explicit Rate(double hz) : rate_(hz) {}
    void sleep() { rate_.sleep(); }

private:
    rclcpp::Rate rate_;
};

class Subscriber
{
public:
    Subscriber() = default;
    explicit Subscriber(rclcpp::SubscriptionBase::SharedPtr subscription) : subscription_(std::move(subscription)) {}

private:
    rclcpp::SubscriptionBase::SharedPtr subscription_;
};

class Publisher
{
public:
    Publisher() = default;

    template <typename MsgT>
    explicit Publisher(std::shared_ptr<rclcpp::Publisher<MsgT>> publisher) : publisher_(publisher)
    {
    }

    template <typename MsgT>
    void publish(const MsgT& msg) const
    {
        auto publisher = std::static_pointer_cast<rclcpp::Publisher<MsgT>>(publisher_);
        publisher->publish(msg);
    }

private:
    std::shared_ptr<void> publisher_;
};

class ServiceClient
{
};

class NodeHandle
{
public:
    NodeHandle() : node_(detail::global_node()) {}
    explicit NodeHandle(const std::string&) : node_(detail::global_node()) {}
    explicit NodeHandle(std::shared_ptr<rclcpp::Node> node) : node_(std::move(node)) {}

    template <typename T>
    void param(const std::string& name, T& value, const T& default_value) const
    {
        const std::string key = detail::param_name(name);
        if (!node_->has_parameter(key)) {
            node_->declare_parameter<T>(key, default_value);
        }
        value = node_->get_parameter(key).get_value<T>();
    }

    template <typename T>
    bool getParam(const std::string& name, T& value) const
    {
        const std::string key = detail::param_name(name);
        if (!node_->has_parameter(key)) {
            return false;
        }
        value = node_->get_parameter(key).get_value<T>();
        return true;
    }

    template <typename MsgT, typename ObjT>
    Subscriber subscribe(const std::string& topic, size_t queue_size,
                         void (ObjT::*callback)(const typename MsgT::ConstPtr&), ObjT* object) const
    {
        auto sub = node_->create_subscription<MsgT>(
            topic, rclcpp::QoS(queue_size),
            [object, callback](const typename MsgT::ConstPtr msg) { (object->*callback)(msg); });
        return Subscriber(sub);
    }

    template <typename ObjT, typename MsgT>
    Subscriber subscribe(const std::string& topic, size_t queue_size,
                         void (ObjT::*callback)(const std::shared_ptr<const MsgT>&), ObjT* object) const
    {
        auto sub = node_->create_subscription<MsgT>(
            topic, rclcpp::QoS(queue_size),
            [object, callback](const std::shared_ptr<const MsgT> msg) { (object->*callback)(msg); });
        return Subscriber(sub);
    }

    template <typename ObjT, typename MsgT>
    Subscriber subscribe(const std::string& topic, size_t queue_size,
                         void (ObjT::*callback)(const std::shared_ptr<MsgT>&), ObjT* object) const
    {
        auto sub = node_->create_subscription<MsgT>(
            topic, rclcpp::QoS(queue_size),
            [object, callback](const std::shared_ptr<const MsgT> msg) {
                auto copy = std::make_shared<MsgT>(*msg);
                (object->*callback)(copy);
            });
        return Subscriber(sub);
    }

    template <typename MsgT>
    Publisher advertise(const std::string& topic, size_t queue_size) const
    {
        return Publisher(node_->create_publisher<MsgT>(topic, rclcpp::QoS(queue_size)));
    }

    std::shared_ptr<rclcpp::Node> node() const { return node_; }

private:
    std::shared_ptr<rclcpp::Node> node_;
};

class AsyncSpinner
{
public:
    explicit AsyncSpinner(size_t) {}
    void start() {}
};

namespace package
{
inline std::string getPath(const std::string& package_name)
{
    return ament_index_cpp::get_package_share_directory(package_name);
}
}  // namespace package
}  // namespace ros

#define ROS_INFO(...) ::ros::detail::log_printf(::ros::logger(), rclcpp::Logger::Level::Info, __VA_ARGS__)
#define ROS_WARN(...) ::ros::detail::log_printf(::ros::logger(), rclcpp::Logger::Level::Warn, __VA_ARGS__)
#define ROS_ERROR(...) ::ros::detail::log_printf(::ros::logger(), rclcpp::Logger::Level::Error, __VA_ARGS__)
#define ROS_DEBUG(...) ::ros::detail::log_printf(::ros::logger(), rclcpp::Logger::Level::Debug, __VA_ARGS__)
#define ROS_FATAL(...) ::ros::detail::log_printf(::ros::logger(), rclcpp::Logger::Level::Fatal, __VA_ARGS__)

#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(::ros::logger(), x)
#define ROS_WARN_STREAM(x) RCLCPP_WARN_STREAM(::ros::logger(), x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(::ros::logger(), x)
#define ROS_DEBUG_STREAM(x) RCLCPP_DEBUG_STREAM(::ros::logger(), x)
