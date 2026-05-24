// Copyright (C) 2024
// Licensed under the Apache-2.0 License.

#ifndef RM_UNIFIED_SERIAL__RM_UNIFIED_SERIAL_NODE_HPP_
#define RM_UNIFIED_SERIAL__RM_UNIFIED_SERIAL_NODE_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <aim_msg/msg/time_info.hpp>

#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <mutex>

namespace rm_unified_serial
{

class UnifiedSerialNode : public rclcpp::Node
{
public:
  explicit UnifiedSerialNode(const rclcpp::NodeOptions & options);
  ~UnifiedSerialNode() override;

private:
  void getParams();
  void receiveData();
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void reopenPort();
  void setParam(const rclcpp::Parameter & param);
  void resetTracker();
  void sendUnifiedData();

  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;

  using ResultFuturePtr = std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  ResultFuturePtr set_param_future_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr ballistic_pitch_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr ballistic_yaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ballistic_fire_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ballistic_tracking_sub_;

  rclcpp::TimerBase::SharedPtr send_timer_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr task_pub_;
  rclcpp::Publisher<aim_msg::msg::TimeInfo>::SharedPtr aim_time_info_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr record_controller_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr game_is_play_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr game_hp_pub_;

  std::thread receive_thread_;

  std::mutex data_mutex_;

  struct BallisticData {
    bool tracking = false;
    float target_pitch = 0;
    float target_yaw = 0;
    bool fire_flag = false;
  } ballistic_data_;

  struct NavData {
    float linear_x = 0, linear_y = 0, linear_z = 0;
    float angular_x = 0, angular_y = 0, angular_z = 0;
    bool has_data = false;
    rclcpp::Time last_update;
  } nav_data_;

  rclcpp::Time last_nav_time_;
  bool use_lio_;
};

}  // namespace rm_unified_serial

#endif  // RM_UNIFIED_SERIAL__RM_UNIFIED_SERIAL_NODE_HPP_
