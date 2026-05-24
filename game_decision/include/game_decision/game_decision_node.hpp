#ifndef GAME_DECISION_NODE_HPP_
#define GAME_DECISION_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class GameDecisionNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  GameDecisionNode();

private:
  void make_decision();
  void navigate_to(double x, double y, const std::string & goal_name);

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr game_is_play_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr game_hp_sub_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_client_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  bool is_play_;
  float current_hp_;
  float hp_threshold_;
  float hp_threshold_ratio_;
  float max_hp_;
  double home_x_;
  double home_y_;
  double occupation_x_;
  double occupation_y_;
  std::string current_goal_;
  bool navigation_active_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

#endif  // GAME_DECISION_NODE_HPP_