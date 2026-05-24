// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#ifndef AIM_PROCESSOR__PROCESSOR_NODE_HPP_
#define AIM_PROCESSOR__PROCESSOR_NODE_HPP_

// ROS
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// STD
#include <memory>
#include <string>
#include <vector>

#include "aim_tracker/tracker.hpp"
#include "aim_msg/msg/aims.hpp"
#include "aim_msg/msg/target.hpp"
#include "aim_msg/msg/tracker_info.hpp"

namespace rm_autoaim
{
using tf2_filter = tf2_ros::MessageFilter<aim_msg::msg::Aims>;
class aim_tracker_node : public rclcpp::Node
{
public:
  explicit aim_tracker_node(const rclcpp::NodeOptions & options);

private:
  void aimsCallback(const aim_msg::msg::Aims::SharedPtr aims_ptr);

  void publishMarkers(const aim_msg::msg::Target & target_msg);

  // Maximum allowable aim distance in the XOY plane
  double max_aim_distance_;

  // The time when the last message was received
  rclcpp::Time last_time_;
  double dt_;

  // Adaptive velocity decay alpha
  double velocity_decay_alpha_;     // 当前帧的自适应 alpha 值
  double alpha_min_;                // alpha 下界（目标剧烈变向时）
  double alpha_max_;                // alpha 上界（目标匀速运动时）
  double acc_threshold_;            // 加速度阈值（超过此值认为剧烈变向）
  double prev_vx_ = 0.0;           // 上一帧 x 方向速度
  double prev_vy_ = 0.0;           // 上一帧 y 方向速度
  double prev_vyaw_ = 0.0;         // 上一帧 yaw 角速度
  bool adaptive_alpha_initialized_ = false;

  // Aim tracker
  double s2qxyz_max_, s2qxyz_min_, s2qyaw_max_, s2qyaw_min_, s2qr_;
  double r_xyz_factor, r_yaw;
  double lost_time_thres_;
  std::unique_ptr<Tracker> tracker_;

  // Reset tracker service
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;

  // Change target service
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_target_srv_;

  // Subscriber with tf2 message_filter
  std::string target_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
  message_filters::Subscriber<aim_msg::msg::Aims> aims_sub_;
  std::shared_ptr<tf2_filter> tf2_filter_;

  // Tracker info publisher
  rclcpp::Publisher<aim_msg::msg::TrackerInfo>::SharedPtr info_pub_;

  // Publisher
  rclcpp::Publisher<aim_msg::msg::Target>::SharedPtr target_pub_;

  // Visualization marker publisher
  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker linear_v_marker_;
  visualization_msgs::msg::Marker angular_v_marker_;
  visualization_msgs::msg::Marker aim_marker_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace rm_autoaim

#endif  // AIM_PROCESSOR__PROCESSOR_NODE_HPP_
