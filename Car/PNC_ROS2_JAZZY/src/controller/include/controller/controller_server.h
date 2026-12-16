#pragma once

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Bool.h>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <string>
#include <vector>

#include "controller/purepursuit.h"

class ControllerServer
{
public:
    ControllerServer(ros::NodeHandle nh, ros::NodeHandle nh_private);

    bool ok() const;
    void spin();

private:
    void loadParams();
    void setupRosIo();
    void pathCallback(const nav_msgs::Path::ConstPtr& msg);
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void startCallback(const std_msgs::Bool::ConstPtr& msg);
    void heartbeatCallback(const std_msgs::Bool::ConstPtr& msg);
    void cancelCallback(const std_msgs::Bool::ConstPtr& msg);
    bool odomFresh() const;
    bool leaseFresh() const;
    bool onPath() const;
    void stopTracking(const std::string& reason);
    void publishCommand(const ControlCommand& command);
    ControlCommand vwlimit(const ControlCommand& command) const;
    void beginFinishOdomAveraging();
    void collectFinishOdomSample(const RobotState& odom_state);
    void writeFinishErrorLog();
    double normalizeAngle(double angle) const;

    ros::NodeHandle nh_;
    ros::Subscriber sub_path_;
    ros::Subscriber sub_odom_;
    ros::Subscriber sub_start_;
    ros::Subscriber sub_heartbeat_;
    ros::Subscriber sub_cancel_;
    ros::Publisher pub_fault_;
    ros::Publisher pub_cmd_;
    ros::Publisher pub_sim_cmd_;
    ros::Publisher pub_arrive_;
    std::string path_topic_;
    std::string odom_topic_;
    std::string start_topic_;
    std::string cmd_vel_topic_;
    std::string sim_cmd_vel_topic_;
    std::string arrive_topic_;
    std::string finish_error_log_path_;
    RobotState robot_state_;
    PathPoint goal_point_;
    nav_msgs::Path active_path_;
    std::vector<RobotState> finish_odom_samples_;

    std::string controller_type_;
    PurePursuit pure_pursuit_;

    double rate_hz_ = 10.0;
    double max_forward_linear_velocity_ = 0.5;
    double max_backward_linear_velocity_ = -0.3;
    double max_angular_velocity_ = 0.3;
    double odom_timeout_ = 0.5;
    double heartbeat_timeout_ = 0.5;
    double max_path_deviation_ = 0.4;
    std::chrono::steady_clock::time_point odom_received_at_{};
    std::chrono::steady_clock::time_point heartbeat_received_at_{};
    ros::Time odom_stamp_;
    bool heartbeat_received_ = false;
    int finish_average_frames_ = 20;
    bool path_reset_ = false;
    bool odom_received_ = false;
    bool start_ = false;
    bool arrive_reported_ = false;
    bool has_goal_point_ = false;
    bool collecting_finish_odom_ = false;
    bool finish_log_written_ = false;
};
