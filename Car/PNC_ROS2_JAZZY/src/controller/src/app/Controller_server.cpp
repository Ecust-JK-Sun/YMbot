#include "controller/controller_server.h"

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

ControllerServer::ControllerServer(ros::NodeHandle nh, ros::NodeHandle nh_private)
    : nh_(nh), pure_pursuit_(nh)
{
    (void)nh_private;
    loadParams();
    setupRosIo();
}

bool ControllerServer::ok() const
{
    return controller_type_ == "pure_pursuit";
}

void ControllerServer::spin()
{
    ros::Rate loop_rate(rate_hz_);
    ROS_INFO("controller_server started with controller_type=%s, rate=%.2fHz",
             controller_type_.c_str(), rate_hz_);

    while (ros::ok()) {
        ros::spinOnce();
        ControlCommand command;
        command.linear_velocity = 0.0;
        command.angular_velocity = 0.0;

        if (start_ && (!odomFresh() || !leaseFresh())) {
            stopTracking(!odomFresh() ? "odometry stale or invalid" : "move client heartbeat expired");
        }
        if (start_ && !onPath()) stopTracking("robot deviated from active path");
        if (odom_received_ && start_ && path_reset_) {
            command = pure_pursuit_.PurePursuitbyYaw(robot_state_);
        }

        if (command.state == ControlState::Finished) {
            if (!arrive_reported_) {
                std_msgs::Bool arrive_msg;
                arrive_msg.data = true;
                pub_arrive_.publish(arrive_msg);
                arrive_reported_ = true;
                beginFinishOdomAveraging();
            }
            ROS_INFO("Arrive at the goal");
            start_ = false;
        }

        publishCommand(command);
        loop_rate.sleep();
    }
}

void ControllerServer::loadParams()
{
    nh_.param<std::string>("controller_server/controller_type", controller_type_, "pure_pursuit");
    nh_.param("controller_server/rate", rate_hz_, 10.0);
    if (rate_hz_ <= 0.0) {
        ROS_WARN("controller_server/rate <= 0, use 10Hz");
        rate_hz_ = 10.0;
    }

    nh_.param("controller_server/path_topic", path_topic_, std::string("/astar_path_o"));
    nh_.param("controller_server/odom_topic", odom_topic_, std::string("/lio/robo/odom"));
    nh_.param("controller_server/start_topic", start_topic_, std::string("/start"));
    nh_.param("controller_server/cmd_vel_topic", cmd_vel_topic_, std::string("/cmd_vel"));
    nh_.param("controller_server/sim_cmd_vel_topic", sim_cmd_vel_topic_, std::string("/car1/cmd_vel"));
    nh_.param("controller_server/arrive_topic", arrive_topic_, std::string("/arrive/finish"));
    nh_.param("controller_server/finish_error_log_path",
              finish_error_log_path_,
              std::string("/tmp/pnc_finish_error_log.txt"));
    nh_.param("controller_server/finish_average_frames", finish_average_frames_, 20);
    nh_.param("controller_server/max_forward_linear_velocity", max_forward_linear_velocity_, 0.5);
    nh_.param("controller_server/max_backward_linear_velocity", max_backward_linear_velocity_, -0.3);
    nh_.param("controller_server/max_angular_velocity", max_angular_velocity_, 0.3);
    nh_.param("controller_server/odom_timeout", odom_timeout_, 0.5);
    nh_.param("controller_server/heartbeat_timeout", heartbeat_timeout_, 0.5);
    nh_.param("controller_server/max_path_deviation", max_path_deviation_, 0.4);
    if (!std::isfinite(max_path_deviation_) || max_path_deviation_ <= 0.0)
        max_path_deviation_ = 0.4;
    if (!std::isfinite(odom_timeout_) || odom_timeout_ <= 0.0 || odom_timeout_ > 1.0)
        odom_timeout_ = 0.5;
    if (!std::isfinite(heartbeat_timeout_) || heartbeat_timeout_ <= 0.0 || heartbeat_timeout_ > 1.0)
        heartbeat_timeout_ = 0.5;
    if (finish_average_frames_ <= 0) {
        ROS_WARN("controller_server/finish_average_frames <= 0, use 20");
        finish_average_frames_ = 20;
    }
}

void ControllerServer::setupRosIo()
{
    sub_path_ = nh_.subscribe<nav_msgs::Path>(path_topic_, 1, &ControllerServer::pathCallback, this);
    sub_odom_ = nh_.subscribe<nav_msgs::Odometry>(odom_topic_, 1, &ControllerServer::odomCallback, this);
    sub_start_ = nh_.subscribe<std_msgs::Bool>(start_topic_, 1, &ControllerServer::startCallback, this);
    sub_heartbeat_ = nh_.subscribe<std_msgs::Bool>("/move_control/heartbeat", 1, &ControllerServer::heartbeatCallback, this);
    sub_cancel_ = nh_.subscribe<std_msgs::Bool>("/move_control/cancel", 1, &ControllerServer::cancelCallback, this);
    pub_fault_ = nh_.advertise<std_msgs::msg::String>("/move_control/fault", 1);
    pub_cmd_ = nh_.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 1);
    pub_sim_cmd_ = nh_.advertise<geometry_msgs::Twist>(sim_cmd_vel_topic_, 1);
    pub_arrive_ = nh_.advertise<std_msgs::Bool>(arrive_topic_, 1);
}

void ControllerServer::pathCallback(const nav_msgs::Path::ConstPtr& msg)
{
    for (const auto& item : msg->poses) {
        const auto& p = item.pose.position;
        const auto& q = item.pose.orientation;
        const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(norm) || norm < 0.5 || norm > 1.5) {
            stopTracking("invalid path");
            return;
        }
    }
    path_reset_ = pure_pursuit_.reset(*msg);
    active_path_ = *msg;
    start_ = false;
    if (path_reset_) {
        arrive_reported_ = false;
        collecting_finish_odom_ = false;
        finish_log_written_ = false;
        finish_odom_samples_.clear();

        const auto& goal_pose = msg->poses.back().pose;
        goal_point_.x = goal_pose.position.x;
        goal_point_.y = goal_pose.position.y;
        goal_point_.yaw = tf2::getYaw(goal_pose.orientation);
        has_goal_point_ = true;
    }
}

void ControllerServer::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    const double age = (ros::Time::now() - ros::Time(msg->header.stamp)).toSec();
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || norm < 0.5 || norm > 1.5 ||
        !std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.angular.z) ||
        !std::isfinite(age) || age < -0.1 || age > odom_timeout_) {
        odom_received_ = false;
        if (start_) stopTracking("odometry stale or invalid");
        return;
    }
    robot_state_.x = msg->pose.pose.position.x;
    robot_state_.y = msg->pose.pose.position.y;
    robot_state_.yaw = tf2::getYaw(msg->pose.pose.orientation);
    robot_state_.linear_velocity = msg->twist.twist.linear.x;
    robot_state_.angular_velocity = msg->twist.twist.angular.z;
    odom_received_ = true;
    odom_received_at_ = std::chrono::steady_clock::now();
    odom_stamp_ = ros::Time(msg->header.stamp);
    collectFinishOdomSample(robot_state_);
}

void ControllerServer::startCallback(const std_msgs::Bool::ConstPtr& msg)
{
    if (!msg->data) {
        start_ = false;
        path_reset_ = false;
        publishCommand(ControlCommand{});
        return;
    }
    if (!path_reset_ || !odomFresh() || !leaseFresh() || !onPath()) {
        stopTracking("start refused: path, fresh odometry and client heartbeat required");
        return;
    }
    start_ = true;
}

void ControllerServer::heartbeatCallback(const std_msgs::Bool::ConstPtr& msg)
{
    heartbeat_received_ = msg->data;
    heartbeat_received_at_ = std::chrono::steady_clock::now();
    if (!msg->data && start_) stopTracking("move client stopped");
}

void ControllerServer::cancelCallback(const std_msgs::Bool::ConstPtr& msg)
{
    if (msg->data) {
        if (start_ || path_reset_) stopTracking("external stop requested");
        start_ = false;
        path_reset_ = false;
        publishCommand(ControlCommand{});
    }
}

bool ControllerServer::odomFresh() const
{
    const double age = (ros::Time::now() - odom_stamp_).toSec();
    return odom_received_ && age >= -0.1 && age <= odom_timeout_ &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - odom_received_at_).count() <= odom_timeout_;
}

bool ControllerServer::leaseFresh() const
{
    return heartbeat_received_ &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - heartbeat_received_at_).count() <= heartbeat_timeout_;
}

bool ControllerServer::onPath() const
{
    for (const auto& item : active_path_.poses) {
        if (std::hypot(item.pose.position.x - robot_state_.x,
                       item.pose.position.y - robot_state_.y) <= max_path_deviation_)
            return true;
    }
    return false;
}

void ControllerServer::stopTracking(const std::string& reason)
{
    start_ = false;
    path_reset_ = false;
    heartbeat_received_ = false;
    publishCommand(ControlCommand{});
    std_msgs::msg::String fault;
    fault.data = reason;
    pub_fault_.publish(fault);
    ROS_ERROR("Tracking stopped: %s; new path and start required", reason.c_str());
}

void ControllerServer::publishCommand(const ControlCommand& command)
{
    if (!std::isfinite(command.linear_velocity) || !std::isfinite(command.angular_velocity)) {
        stopTracking("non-finite control command");
        return;
    }
    const ControlCommand limited_command = vwlimit(command);
    geometry_msgs::Twist cmd_msg;
    cmd_msg.linear.x = limited_command.linear_velocity;
    cmd_msg.angular.z = limited_command.angular_velocity;
    pub_cmd_.publish(cmd_msg);
    if (sim_cmd_vel_topic_ != cmd_vel_topic_) {
        pub_sim_cmd_.publish(cmd_msg);
    }
}

ControlCommand ControllerServer::vwlimit(const ControlCommand& command) const
{
    ControlCommand limited_command = command;
    double scale = 1.0;

    if (limited_command.linear_velocity > max_forward_linear_velocity_) {
        scale = std::min(scale, max_forward_linear_velocity_ / limited_command.linear_velocity);
    } else if (limited_command.linear_velocity < max_backward_linear_velocity_) {
        scale = std::min(scale, max_backward_linear_velocity_ / limited_command.linear_velocity);
    }

    if (limited_command.angular_velocity > max_angular_velocity_) {
        scale = std::min(scale, max_angular_velocity_ / limited_command.angular_velocity);
    } else if (limited_command.angular_velocity < -max_angular_velocity_) {
        scale = std::min(scale, -max_angular_velocity_ / limited_command.angular_velocity);
    }

    if (scale < 1.0) {
        limited_command.linear_velocity *= scale;
        limited_command.angular_velocity *= scale;
    }
    return limited_command;
}

void ControllerServer::beginFinishOdomAveraging()
{
    if (!has_goal_point_) {
        ROS_WARN("No goal point recorded, skip finish error log");
        return;
    }

    finish_odom_samples_.clear();
    collecting_finish_odom_ = true;
    finish_log_written_ = false;
    ROS_INFO("Start collecting %d odom frames after Finished", finish_average_frames_);
}

void ControllerServer::collectFinishOdomSample(const RobotState& odom_state)
{
    if (!collecting_finish_odom_ || finish_log_written_) {
        return;
    }

    finish_odom_samples_.push_back(odom_state);
    if (static_cast<int>(finish_odom_samples_.size()) >= finish_average_frames_) {
        collecting_finish_odom_ = false;
        writeFinishErrorLog();
    }
}

void ControllerServer::writeFinishErrorLog()
{
    if (finish_odom_samples_.empty() || !has_goal_point_) {
        return;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_sin_yaw = 0.0;
    double sum_cos_yaw = 0.0;
    for (const auto& sample : finish_odom_samples_) {
        sum_x += sample.x;
        sum_y += sample.y;
        sum_sin_yaw += std::sin(sample.yaw);
        sum_cos_yaw += std::cos(sample.yaw);
    }

    const double inv_count = 1.0 / static_cast<double>(finish_odom_samples_.size());
    const double avg_x = sum_x * inv_count;
    const double avg_y = sum_y * inv_count;
    const double avg_yaw = std::atan2(sum_sin_yaw, sum_cos_yaw);

    const double error_x = avg_x - goal_point_.x;
    const double error_y = avg_y - goal_point_.y;
    const double error_xy = std::hypot(error_x, error_y);
    const double error_yaw = normalizeAngle(avg_yaw - goal_point_.yaw);

    std::ofstream log_file(finish_error_log_path_, std::ios::out | std::ios::app);
    if (!log_file.is_open()) {
        ROS_ERROR("Failed to open finish error log: %s", finish_error_log_path_.c_str());
        return;
    }

    const ros::Time now = ros::Time::now();
    log_file << std::fixed << std::setprecision(6)
             << " goal_x " << goal_point_.x
             << " goal_y " << goal_point_.y
             << " goal_yaw " << goal_point_.yaw
             << " avg_odom_x " << avg_x
             << " avg_odom_y " << avg_y
             << " avg_odom_yaw " << avg_yaw
             << " error_x " << error_x
             << " error_y " << error_y
             << " error_xy " << error_xy
             << " error_yaw " << error_yaw
             << '\n';

    finish_log_written_ = true;
    ROS_INFO("xy_error=%.4f m, yaw_error=%.4f rad",
             error_xy, error_yaw);
}

double ControllerServer::normalizeAngle(double angle) const
{
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle <= -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}
int main(int argc, char **argv)
{
    setlocale(LC_CTYPE, "zh_CN.utf8");
    ros::init(argc, argv, "controller_server");

    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");

    ControllerServer server(nh, nh_private);

    server.spin();
    return 0;
}
