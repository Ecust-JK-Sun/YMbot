#pragma once

#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace tf
{
inline double getYaw(const geometry_msgs::msg::Quaternion& q)
{
    return tf2::getYaw(q);
}

inline geometry_msgs::msg::Quaternion createQuaternionMsgFromYaw(double yaw)
{
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    return tf2::toMsg(q);
}
}  // namespace tf
