#include "ros/ROSWrapper.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "super_lio/msg/cloud_pose.hpp"
#include "super_lio/msg/cloud_pose2.hpp"

using namespace BASIC;

namespace LI2Sup {
namespace {

std::vector<float> toFloatVector(const std::vector<double>& input) {
  std::vector<float> output;
  output.reserve(input.size());
  for (double value : input) {
    output.push_back(static_cast<float>(value));
  }
  return output;
}

inline double stampToSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) +
         static_cast<double>(t.nanosec) * 1e-9;
}

inline builtin_interfaces::msg::Time toRosTime(double t_sec) {
  builtin_interfaces::msg::Time t;
  if (t_sec < 0.0) {
    return t;
  }
  t.sec = static_cast<int32_t>(std::floor(t_sec));
  t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
  return t;
}

bool isPointInRobotSize(double x, double y) {
  if (g_lidar_repub_robot_size.size() != 4) {
    return false;
  }

  const float min_x = std::min(g_lidar_repub_robot_size[0], g_lidar_repub_robot_size[1]);
  const float max_x = std::max(g_lidar_repub_robot_size[0], g_lidar_repub_robot_size[1]);
  const float min_y = std::min(g_lidar_repub_robot_size[2], g_lidar_repub_robot_size[3]);
  const float max_y = std::max(g_lidar_repub_robot_size[2], g_lidar_repub_robot_size[3]);

  return x >= min_x && x <= max_x && y >= min_y && y <= max_y;
}

inline bool validPoint(double x, double y, double z) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }

  const double d2 = x * x + y * y + z * z;
  return d2 > g_blind2 && d2 < g_maxrange2;
}

}  // namespace

void LoadParamFromRos(rclcpp::Node& node) {
  node.declare_parameter<bool>("lio.map.save_map", true);
  node.get_parameter("lio.map.save_map", g_save_map);
  LOG(INFO) << GREEN << " ---> [Param] map/save_map: "
            << (g_save_map ? "true" : "false") << RESET;

  node.declare_parameter<bool>("lio.map.if_filter", true);
  node.get_parameter("lio.map.if_filter", g_if_filter);

  node.declare_parameter<std::string>("lio.map.save_map_dir", "map");
  node.get_parameter("lio.map.save_map_dir", g_save_map_dir);
  g_save_map_dir = g_root_dir + g_save_map_dir;

  node.declare_parameter<std::string>("lio.map.map_name", "map.pcd");
  node.get_parameter("lio.map.map_name", g_map_name);

  double temp_double = 0.0;
  node.declare_parameter<double>("lio.map.ds_size", 0.25);
  node.get_parameter("lio.map.ds_size", temp_double);
  g_map_ds_size = static_cast<float>(temp_double);

  node.declare_parameter<int>("lio.map.save_interval", 500);
  node.get_parameter("lio.map.save_interval", g_pcd_save_interval);

  node.declare_parameter<bool>("lio.eva.timer", false);
  node.get_parameter("lio.eva.timer", g_time_eva);

  node.declare_parameter<std::string>("lio.ros.lidar_topic", "/livox/lidar");
  node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

  node.declare_parameter<std::string>("lio.ros.imu_topic", "/livox/imu");
  node.get_parameter("lio.ros.imu_topic", g_imu_topic);

  node.declare_parameter<int>("lio.sensor.lidar_type", 1);
  node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

  node.declare_parameter<double>("lio.sensor.blind", 0.1);
  node.get_parameter("lio.sensor.blind", temp_double);
  g_blind2 = static_cast<float>(temp_double * temp_double);

  node.declare_parameter<double>("lio.sensor.maxrange", 50.0);
  node.get_parameter("lio.sensor.maxrange", temp_double);
  g_maxrange2 = static_cast<float>(temp_double * temp_double);

  node.declare_parameter<int>("lio.sensor.filter_rate", 3);
  node.get_parameter("lio.sensor.filter_rate", g_filter_rate);
  if (g_filter_rate <= 0) {
    g_filter_rate = 1;
  }

  node.declare_parameter<bool>("lio.sensor.enable_downsample", true);
  node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

  node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.25);
  node.get_parameter("lio.sensor.voxel_fliter_size", temp_double);
  g_voxel_fliter_size = static_cast<float>(temp_double);

  std::vector<double> temp_vector;
  node.declare_parameter<std::vector<double>>(
      "lio.lidar_repub.robot_size",
      std::vector<double>{});
  node.get_parameter("lio.lidar_repub.robot_size", temp_vector);
  g_lidar_repub_robot_size = toFloatVector(temp_vector);

  node.declare_parameter<double>("lio.lidar_repub.minz", -std::numeric_limits<double>::max());
  node.get_parameter("lio.lidar_repub.minz", temp_double);
  g_lidar_repub_minz = static_cast<float>(temp_double);

  node.declare_parameter<double>("lio.lidar_repub.maxz", std::numeric_limits<double>::max());
  node.get_parameter("lio.lidar_repub.maxz", temp_double);
  g_lidar_repub_maxz = static_cast<float>(temp_double);

  node.declare_parameter<double>("lio.lidar_repub.danger_box_r", 0.0);
  node.get_parameter("lio.lidar_repub.danger_box_r", temp_double);
  g_lidar_repub_danger_box_r = static_cast<float>(temp_double);

  node.declare_parameter<std::vector<double>>(
      "lio.lidar_repub.danger_box_z",
      std::vector<double>{});
  node.get_parameter("lio.lidar_repub.danger_box_z", temp_vector);
  g_lidar_repub_danger_box_z = toFloatVector(temp_vector);

  node.declare_parameter<double>("lio.sensor.gravity_norm", 9.7946);
  node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

  node.declare_parameter<int>("lio.sensor.imu_type", 1);
  node.get_parameter("lio.sensor.imu_type", g_imu_type);

  node.declare_parameter<double>("lio.sensor.imu_na", 0.1);
  node.get_parameter("lio.sensor.imu_na", g_imu_na);

  node.declare_parameter<double>("lio.sensor.imu_ng", 0.1);
  node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

  node.declare_parameter<double>("lio.sensor.imu_nba", 0.0001);
  node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

  node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0001);
  node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

  std::vector<double> extrinsic_lidar_imu;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.lidar_imu",
      {-0.011, -0.02329, 0.04412,
       1.0, 0.0, 0.0,
       0.0, 1.0, 0.0,
       0.0, 0.0, 1.0});
  node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);
  if (extrinsic_lidar_imu.size() != 12) {
    throw std::runtime_error("lio.extrinsic.lidar_imu must contain 12 values");
  }

  V3 __t(
      extrinsic_lidar_imu[0],
      extrinsic_lidar_imu[1],
      extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) {
    r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  }
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);

  std::vector<double> extrinsic_odom_robo;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.odom_robo",
      {1.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);
  if (extrinsic_odom_robo.size() != 6) {
    throw std::runtime_error("lio.extrinsic.odom_robo must contain 6 values");
  }

  __t = V3(
      extrinsic_odom_robo[0],
      extrinsic_odom_robo[1],
      extrinsic_odom_robo[2]);
  auto temp_R =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0, Eigen::Vector3d::UnitX());

  g_odom_robo.R_ = temp_R.cast<scalar>();
  M3 _R = g_odom_robo.R_.transpose();
  g_odom_robo = SE3(_R, __t);

  auto temp_R_yaw =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

  int hash_capacity = 2000000;
  node.declare_parameter<int>("lio.hash_map.hash_capacity", hash_capacity);
  node.get_parameter("lio.hash_map.hash_capacity", hash_capacity);
  g_ivox_capacity = static_cast<std::size_t>(hash_capacity);

  node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
  node.get_parameter("lio.hash_map.vox_resolution", temp_double);
  g_ivox_resolution = static_cast<float>(temp_double);

  node.declare_parameter<int>("lio.kf.kf_type", 0);
  node.get_parameter("lio.kf.kf_type", g_kf_type);

  node.declare_parameter<int>("lio.kf.kf_max_iterations", 4);
  node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

  node.declare_parameter<bool>("lio.kf.kf_align_gravity", true);
  node.get_parameter("lio.kf.kf_align_gravity", g_kf_align_gravity);

  node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.001);
  node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

  node.declare_parameter<double>("lio.submap.submap_resolution", 0.5);
  node.get_parameter("lio.submap.submap_resolution", g_submap_resolution);

  node.declare_parameter<int>("lio.submap.submap_capacity", 1000000);
  node.get_parameter("lio.submap.submap_capacity", g_submap_capacity);

  node.declare_parameter<bool>("lio.output.robot", false);
  node.get_parameter("lio.output.robot", g_2_robot);

  node.declare_parameter<bool>("lio.output.planner", false);
  node.get_parameter("lio.output.planner", g_planner_enable);

  node.declare_parameter<bool>("lio.output.plan_env_world", false);
  node.get_parameter("lio.output.plan_env_world", g_2_plan_env_world);

  node.declare_parameter<bool>("lio.output.plan_env_body", false);
  node.get_parameter("lio.output.plan_env_body", g_2_plan_env_body);

  node.declare_parameter<bool>("lio.output.ml_map", false);
  node.get_parameter("lio.output.ml_map", g_2_ml_map);

  node.declare_parameter<bool>("lio.output.map", true);
  node.get_parameter("lio.output.map", g_visual_map);

  node.declare_parameter<bool>("lio.output.dense", true);
  node.get_parameter("lio.output.dense", g_visual_dense);

  node.declare_parameter<int>("lio.output.pub_step", 1);
  node.get_parameter("lio.output.pub_step", g_pub_step);
  if (g_pub_step <= 0) {
    g_pub_step = 1;
  }

  node.declare_parameter<bool>("lio.relocation.update_map", false);
  node.get_parameter("lio.relocation.update_map", g_update_map);

  std::vector<double> init_pose;
  node.declare_parameter<std::vector<double>>(
      "lio.relocation.init_pose",
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  node.get_parameter("lio.relocation.init_pose", init_pose);
  if (init_pose.size() == 6) {
    g_init_px = init_pose[0];
    g_init_py = init_pose[1];
    g_init_pz = init_pose[2];
    g_init_roll = init_pose[3];
    g_init_pitch = init_pose[4];
    g_init_yaw = init_pose[5];
  } else {
    g_init_px = 0.0;
    g_init_py = 0.0;
    g_init_pz = 0.0;
    g_init_roll = 0.0;
    g_init_pitch = 0.0;
    g_init_yaw = 0.0;
  }

  LOG(INFO) << GREEN << " ---> [Params]: Load from ROS2 parameter server."
            << RESET;
}

std::tuple<float, float, float> getColorFromVelocity(float velocity, float max_velocity) {
  const float ratio = std::clamp(velocity / max_velocity, 0.0f, 1.0f);
  float r;
  float g;
  float b;
  if (ratio < 0.5f) {
    const float t = ratio / 0.5f;
    r = 0.0f;
    g = t;
    b = 1.0f;
  } else {
    const float t = (ratio - 0.5f) / 0.5f;
    r = t;
    g = 1.0f - t;
    b = 1.0f - t;
  }
  return {r, g, b};
}

void livox2pcl(
    const livox_ros_driver2::msg::CustomMsg::SharedPtr& msg,
    CloudPtr& point_cloud) {
  point_cloud->clear();
  CloudPtr cloud_full(new PointCloudType());
  const int plsize = msg->point_num;
  if (plsize <= 1) {
    return;
  }

  cloud_full->resize(plsize);
  point_cloud->reserve(plsize);
  std::vector<bool> is_valid_pt(plsize, false);
  std::vector<std::size_t> index(plsize - 1);
  std::iota(std::begin(index), std::end(index), 1);

  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const std::size_t& i) {
    if ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00) {
      cloud_full->at(i).x = msg->points[i].x;
      cloud_full->at(i).y = msg->points[i].y;
      cloud_full->at(i).z = msg->points[i].z;
      cloud_full->at(i).intensity = msg->points[i].reflectivity;

      if ((std::abs(cloud_full->at(i).x - cloud_full->at(i - 1).x) > 1e-7) ||
          (std::abs(cloud_full->at(i).y - cloud_full->at(i - 1).y) > 1e-7) ||
          (std::abs(cloud_full->at(i).z - cloud_full->at(i - 1).z) > 1e-7)) {
        const double normal_dis =
            cloud_full->at(i).x * cloud_full->at(i).x +
            cloud_full->at(i).y * cloud_full->at(i).y +
            cloud_full->at(i).z * cloud_full->at(i).z;
        if (normal_dis > g_blind2 && normal_dis < g_maxrange2 &&
            !isPointInRobotSize(cloud_full->at(i).x, cloud_full->at(i).y)) {
          is_valid_pt[i] = true;
        }
      }
    }
  });

  for (int i = 1; i < plsize; ++i) {
    if (is_valid_pt[i]) {
      point_cloud->points.push_back(cloud_full->at(i));
    }
  }
}

std::string lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size())) {
    return "UNKNOWN";
  }
  return LID_TYPE_NAMES[type];
}

ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options)
    : rclcpp::Node("super_lio", options) {
  LoadParamFromRos(*this);
  LOG(INFO) << GREEN << " ---> Using Lidar type: "
            << lidarTypeToString(g_lidar_type) << RESET;

  msg_path_point_.header.frame_id = "world";
  msg2uav_.header.frame_id = "world";
  path_.header.frame_id = "world";
  path_robot_.header.frame_id = "world";

  setupIO();
}

void ROSWrapper::setupIO() {
  cb_sensor_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = cb_sensor_;

  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(10000))
                     .best_effort()
                     .durability_volatile();

  auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(1000))
                       .best_effort()
                       .durability_volatile();

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      g_imu_topic,
      imu_qos,
      std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sub_opt);

  if (g_lidar_type == LID_TYPE::LIVOX) {
    sub_lidar_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        g_lidar_topic,
        lidar_qos,
        std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1),
        sub_opt);
  } else {
    sub_lidar_std_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        g_lidar_topic,
        lidar_qos,
        std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
        sub_opt);
  }

  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/odom", 100);
  pub_imu_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/imu/odom", 10);
  pub_robo_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/robo/odom", 10);
  pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/lio/path", 1);
  pub_path_robot_ = this->create_publisher<nav_msgs::msg::Path>("/lio/path_robot", 1);
  pub_cloud_imu_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lio/cloud_imu", 10);
  pub_cloud_world_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lio/cloud_world", 10);
  pub_danger_box_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/lio/danger_box",
      rclcpp::QoS(1).transient_local().reliable());

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
}

void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
  if (msg->point_num < 10) {
    return;
  }

  LidarData lidar_data;
  const std::size_t ptsize = msg->point_num;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  lidar_data.pc->reserve(ptsize / g_filter_rate + 1);

  double offset_time = 0.0;
  for (std::size_t i = 0; i < ptsize; i += g_filter_rate) {
    const auto& pt = msg->points[i];
    const auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00) {
      const auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (dis > g_blind2 && dis < g_maxrange2 && !isPointInRobotSize(pt.x, pt.y)) {
        offset_time = pt.offset_time * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
      }
    }
  }

  lidar_data.start_time = stampToSec(msg->header.stamp);
  lidar_data.end_time = lidar_data.start_time + offset_time;
  lidar_buffer_.push_back(lidar_data);
}

void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  if (msg->data.size() < 10) {
    return;
  }

  LidarData lidar_data;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

  double offset_time = 0.0;

  switch (g_lidar_type) {
    case LID_TYPE::HESAI16: {
      pcl::PointCloud<hesai_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      if (pl_orig.empty()) {
        return;
      }
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      const double time_begin = pl_orig.points[0].timestamp;
      lidar_data.start_time = time_begin;
      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z)) {
          continue;
        }
        offset_time = pt.timestamp - time_begin;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      lidar_data.end_time = time_begin + offset_time;
      break;
    }
    case LID_TYPE::VEL_NCLT: {
      pcl::PointCloud<NCLT::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);
      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z)) {
          continue;
        }
        offset_time = pt.time * 1e-6;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, 1.0, offset_time);
      }
      lidar_data.end_time = lidar_data.start_time + offset_time;
      break;
    }
    case LID_TYPE::VELO16:
    case LID_TYPE::VELO32: {
      pcl::PointCloud<velodyne_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);
      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z)) {
          continue;
        }
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, pt.time);
      }
      if (lidar_data.pc->empty()) {
        return;
      }
      lidar_data.end_time = lidar_data.start_time + lidar_data.pc->points.back().offset_time;
      break;
    }
    case LID_TYPE::OUSTER: {
      pcl::PointCloud<ouster_ros::Point> pl_orig;
      pcl::fromROSMsg(*msg, pl_orig);
      lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
      lidar_data.start_time = stampToSec(msg->header.stamp);
      for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate) {
        auto& pt = pl_orig.points[i];
        if (!validPoint(pt.x, pt.y, pt.z)) {
          continue;
        }
        offset_time = pt.t * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.intensity, offset_time);
      }
      lidar_data.end_time = lidar_data.start_time + offset_time;
      break;
    }
    default:
      return;
  }

  if (!lidar_data.pc || lidar_data.pc->empty()) {
    return;
  }
  lidar_buffer_.push_back(lidar_data);
}

void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg) {
  IMUData data;
  data.secs = stampToSec(msg->header.stamp);
  data.acc = V3(
      msg->linear_acceleration.x,
      msg->linear_acceleration.y,
      msg->linear_acceleration.z);
  data.gyr = V3(
      msg->angular_velocity.x,
      msg->angular_velocity.y,
      msg->angular_velocity.z);

  if (data.secs < last_timestamp_imu_) {
    LOG(WARNING) << "imu loop back, clear buffer";
    imu_buffer_.clear();
    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;
    return;
  }

  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;

  if (!eskf_) {
    return;
  }

  DynamicState imu_state;
  DynamicState robo_state;
  if (eskf_->Predict(data, imu_state, robo_state)) {
    if (!imu_state.p.allFinite() || !imu_state.R.allFinite() ||
        !robo_state.p.allFinite() || !robo_state.R.allFinite()) {
      RCLCPP_ERROR(this->get_logger(), "Non-finite predicted pose; stopping localization.");
      rclcpp::shutdown();
      return;
    }
    nav_msgs::msg::Odometry odom_imu;
    nav_msgs::msg::Odometry odom_robo;

    odom_imu.pose.pose.position.x = imu_state.p(0);
    odom_imu.pose.pose.position.y = imu_state.p(1);
    odom_imu.pose.pose.position.z = imu_state.p(2);

    Quat q_imu(imu_state.R);
    q_imu.normalize();
    odom_imu.pose.pose.orientation.x = q_imu.x();
    odom_imu.pose.pose.orientation.y = q_imu.y();
    odom_imu.pose.pose.orientation.z = q_imu.z();
    odom_imu.pose.pose.orientation.w = q_imu.w();

    odom_imu.twist.twist.linear.x = imu_state.v(0);
    odom_imu.twist.twist.linear.y = imu_state.v(1);
    odom_imu.twist.twist.linear.z = imu_state.v(2);
    odom_imu.twist.twist.angular.x = imu_state.w(0);
    odom_imu.twist.twist.angular.y = imu_state.w(1);
    odom_imu.twist.twist.angular.z = imu_state.w(2);

    odom_robo.pose.pose.position.x = robo_state.p(0);
    odom_robo.pose.pose.position.y = robo_state.p(1);
    odom_robo.pose.pose.position.z = robo_state.p(2);

    Quat q_robo(robo_state.R);
    q_robo.normalize();
    odom_robo.pose.pose.orientation.x = q_robo.x();
    odom_robo.pose.pose.orientation.y = q_robo.y();
    odom_robo.pose.pose.orientation.z = q_robo.z();
    odom_robo.pose.pose.orientation.w = q_robo.w();

    odom_imu.header.stamp = msg->header.stamp;
    odom_robo.header.stamp = msg->header.stamp;
    odom_imu.header.frame_id = "world";
    odom_robo.header.frame_id = "world";
    pub_imu_odom_->publish(odom_imu);
    pub_robo_odom_->publish(odom_robo);
  }
}

bool ROSWrapper::sync_measure(MeasureGroup& meas) {
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }

  if (last_timestamp_lidar_ > meas.lidar.end_time) {
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }

  if (last_timestamp_imu_ < meas.lidar.end_time) {
    return false;
  }

  double imu_time = imu_buffer_.front().secs;
  meas.imu.clear();
  while (!imu_buffer_.empty() && imu_time < meas.lidar.end_time) {
    imu_time = imu_buffer_.front().secs;
    if (imu_time > meas.lidar.end_time) {
      break;
    }
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  last_timestamp_lidar_ = meas.lidar.end_time;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}

void ROSWrapper::pub_odom(const NavState& state) {
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "world";
  odom.child_frame_id = "imu";
  odom.header.stamp = toRosTime(state.timestamp);
  odom.pose.pose.position.x = state.p[0];
  odom.pose.pose.position.y = state.p[1];
  odom.pose.pose.position.z = state.p[2];

  V4 temp_q = state.R.coeffs();
  odom.pose.pose.orientation.x = temp_q[0];
  odom.pose.pose.orientation.y = temp_q[1];
  odom.pose.pose.orientation.z = temp_q[2];
  odom.pose.pose.orientation.w = temp_q[3];

  odom.twist.twist.linear.x = state.v[0];
  odom.twist.twist.linear.y = state.v[1];
  odom.twist.twist.linear.z = state.v[2];

  pub_odom_->publish(odom);

  V3 robo_position = state.R.R_ * (-g_odom_robo.R_ * g_odom_robo.t_) + state.p;
  M3 robo_rotation = state.R.R_ * g_odom_robo.R_;
  Quat robo_quat(robo_rotation);
  robo_quat.normalize();

  geometry_msgs::msg::TransformStamped world_to_robot;
  world_to_robot.header.stamp = odom.header.stamp;
  world_to_robot.header.frame_id = "world";
  world_to_robot.child_frame_id = "robot";
  world_to_robot.transform.translation.x = robo_position[0];
  world_to_robot.transform.translation.y = robo_position[1];
  world_to_robot.transform.translation.z = robo_position[2];
  world_to_robot.transform.rotation.x = robo_quat.x();
  world_to_robot.transform.rotation.y = robo_quat.y();
  world_to_robot.transform.rotation.z = robo_quat.z();
  world_to_robot.transform.rotation.w = robo_quat.w();
  tf_broadcaster_->sendTransform(world_to_robot);

  if (g_2_robot) {
    static auto pub_msg2uav_ =
        this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mavros/vision_pose/pose",
            10);
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.header.frame_id = "world";
    msg2uav_.pose.position.x = robo_position[0];
    msg2uav_.pose.position.y = robo_position[1];
    msg2uav_.pose.position.z = robo_position[2];
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if ((last_path_point_ - robo_position).norm() > 0.1) {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.header = odom.header;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_->publish(path_);

    path_robot_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped robot_point;
    robot_point.header.stamp = odom.header.stamp;
    robot_point.header.frame_id = "world";
    robot_point.pose.position.x = robo_position[0];
    robot_point.pose.position.y = robo_position[1];
    robot_point.pose.position.z = robo_position[2];
    robot_point.pose.orientation.w = robo_quat.w();
    robot_point.pose.orientation.x = robo_quat.x();
    robot_point.pose.orientation.y = robo_quat.y();
    robot_point.pose.orientation.z = robo_quat.z();
    path_robot_.poses.push_back(robot_point);
    pub_path_robot_->publish(path_robot_);

    last_path_point_ = robo_position;
  }
}

void ROSWrapper::pub_cloud_imu(const CloudPtr& pc, double time) {
  CloudPtr filtered_pc(new PointCloudType());
  filtered_pc->reserve(pc->size());

  const bool filter_robot = g_lidar_repub_robot_size.size() == 4;
  const float min_x = filter_robot ? std::min(g_lidar_repub_robot_size[0], g_lidar_repub_robot_size[1]) : 0.0f;
  const float max_x = filter_robot ? std::max(g_lidar_repub_robot_size[0], g_lidar_repub_robot_size[1]) : 0.0f;
  const float min_y = filter_robot ? std::min(g_lidar_repub_robot_size[2], g_lidar_repub_robot_size[3]) : 0.0f;
  const float max_y = filter_robot ? std::max(g_lidar_repub_robot_size[2], g_lidar_repub_robot_size[3]) : 0.0f;

  for (const auto& pt : pc->points) {
    if (pt.z < g_lidar_repub_minz || pt.z > g_lidar_repub_maxz) {
      continue;
    }

    if (filter_robot &&
        pt.x >= min_x && pt.x <= max_x &&
        pt.y >= min_y && pt.y <= max_y) {
      continue;
    }
    filtered_pc->push_back(pt);
  }

  filtered_pc->width = filtered_pc->size();
  filtered_pc->height = 1;
  filtered_pc->is_dense = false;

  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*filtered_pc, cloud);
  cloud.header.frame_id = "imu";
  cloud.header.stamp = toRosTime(time);
  pub_cloud_imu_->publish(cloud);

  visualization_msgs::msg::Marker danger_box;
  danger_box.header.frame_id = "imu";
  danger_box.header.stamp = cloud.header.stamp;
  danger_box.ns = "lidar_repub";
  danger_box.id = 0;

  const bool has_danger_box_z = g_lidar_repub_danger_box_z.size() == 2;
  const float box_min_z =
      has_danger_box_z ? std::min(g_lidar_repub_danger_box_z[0], g_lidar_repub_danger_box_z[1])
                       : g_lidar_repub_minz;
  const float box_max_z =
      has_danger_box_z ? std::max(g_lidar_repub_danger_box_z[0], g_lidar_repub_danger_box_z[1])
                       : g_lidar_repub_maxz;

  if (filter_robot && box_max_z > box_min_z) {
    const float box_min_x = min_x - g_lidar_repub_danger_box_r;
    const float box_max_x = max_x + g_lidar_repub_danger_box_r;
    const float box_min_y = min_y - g_lidar_repub_danger_box_r;
    const float box_max_y = max_y + g_lidar_repub_danger_box_r;

    danger_box.type = visualization_msgs::msg::Marker::CUBE;
    danger_box.action = visualization_msgs::msg::Marker::ADD;
    danger_box.pose.position.x = 0.5f * (box_min_x + box_max_x);
    danger_box.pose.position.y = 0.5f * (box_min_y + box_max_y);
    danger_box.pose.position.z = 0.5f * (box_min_z + box_max_z);
    danger_box.pose.orientation.w = 1.0;
    danger_box.scale.x = box_max_x - box_min_x;
    danger_box.scale.y = box_max_y - box_min_y;
    danger_box.scale.z = box_max_z - box_min_z;
    danger_box.color.r = 0.0f;
    danger_box.color.g = 1.0f;
    danger_box.color.b = 0.85f;
    danger_box.color.a = 0.32f;
  } else {
    danger_box.action = visualization_msgs::msg::Marker::DELETE;
  }
  pub_danger_box_->publish(danger_box);
}

void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time) {
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = toRosTime(time);
  pub_cloud_world_->publish(cloud);
}

void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time) {
  static auto pub_cloud2robot_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/lio/robo/cloud_world",
          10);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = "world";
  cloud.header.stamp = toRosTime(time);
  pub_cloud2robot_->publish(cloud);
}

void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, const NavState& state) {
  static auto pub_output2robot_ =
      this->create_publisher<super_lio::msg::CloudPose>(
          "/lio/body/cloud_pose",
          10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_output2robot_->publish(cloud_pose);
}

void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, const NavState& state) {
  static auto pub_output2robot_ =
      this->create_publisher<super_lio::msg::CloudPose>(
          "/lio/world/cloud_pose",
          10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_output2robot_->publish(cloud_pose);
}

void ROSWrapper::pub_cloud_body_pose(const BASIC::VV3& pc_body, const NavState& state) {
  static auto pub_msg_ =
      this->create_publisher<super_lio::msg::CloudPose2>(
          "/lio/dense/cloud_pose",
          10);

  super_lio::msg::CloudPose2 cloud_pose;
  cloud_pose.header.stamp = toRosTime(state.timestamp);

  cloud_pose.pose.reserve(12);
  cloud_pose.pose.push_back(state.p[0]);
  cloud_pose.pose.push_back(state.p[1]);
  cloud_pose.pose.push_back(state.p[2]);

  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      cloud_pose.pose.push_back(state.R.R_(r, c));
    }
  }

  cloud_pose.cloud_lidar.reserve(pc_body.size() * 3);
  for (const auto& pt : pc_body) {
    cloud_pose.cloud_lidar.push_back(pt[0]);
    cloud_pose.cloud_lidar.push_back(pt[1]);
    cloud_pose.cloud_lidar.push_back(pt[2]);
  }

  pub_msg_->publish(cloud_pose);
}

void ROSWrapper::pub_processing_time(
    double time,
    double current_time,
    double mean_time,
    double std_time) {
  static auto pub_process_time_ =
      this->create_publisher<geometry_msgs::msg::PoseStamped>(
          "/lio/processing_time",
          10);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = toRosTime(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_process_time_->publish(msg);
}

void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map) {
  pcl::toROSMsg(*global_map, global_map_msg_);
  global_map_msg_.header.frame_id = "world";

  if (!global_map_pub_) {
    global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/global_map",
        rclcpp::QoS(1).transient_local().reliable());
  }

  if (!global_map_timer_) {
    global_map_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        [this]() {
          static int count = -1;
          static int publish_interval = 1;
          count++;
          if (count % publish_interval != 0) {
            return;
          }
          count = 0;
          publish_interval++;
          if (publish_interval > 10) {
            publish_interval = 10;
          }
          global_map_msg_.header.stamp = this->now();
          global_map_pub_->publish(global_map_msg_);
        });
  }
}

void ROSWrapper::set_initial_data(
    BASIC::SE3& init_pose,
    bool& flg_get_init_guess,
    bool flg_finish_init) {
  if (flg_finish_init) {
    init_pose_sub_.reset();
    return;
  }

  if (init_pose_sub_) {
    return;
  }

  init_pose_sub_ =
      this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/initialpose",
          1,
          [this, &init_pose, &flg_get_init_guess](
              const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
            V3 init_translation;
            init_translation <<
                msg->pose.pose.position.x,
                msg->pose.pose.position.y,
                0.2;

            const double x = msg->pose.pose.orientation.x;
            const double y = msg->pose.pose.orientation.y;
            const double z = msg->pose.pose.orientation.z;
            const double w = msg->pose.pose.orientation.w;

            Quat init_rotation(w, x, y, z);
            init_pose = SE3(SO3(init_rotation.toRotationMatrix()), init_translation);
            flg_get_init_guess = true;

            LOG(INFO) << YELLOW
                      << " ---> GET Initial guess: "
                      << init_translation.transpose()
                      << " yaw: "
                      << init_rotation.toRotationMatrix()
                             .eulerAngles(0, 1, 2)
                             .transpose()
                      << RESET;
          });
}

}  // namespace LI2Sup
