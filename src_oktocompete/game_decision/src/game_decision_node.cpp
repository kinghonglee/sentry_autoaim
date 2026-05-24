#include <memory>
#include <string>
#include <iostream>
#include "game_decision/game_decision_node.hpp"

using namespace std::chrono_literals;
using namespace tf2_ros;

GameDecisionNode::GameDecisionNode()
: Node("game_decision_node"),
  is_play_(false),
  current_hp_(0),
  navigation_active_(false)
{
  this->declare_parameter("home_x", 0.0);
  this->declare_parameter("home_y", 0.0);
  this->declare_parameter("occupation_x", 0.0);
  this->declare_parameter("occupation_y", 0.0);
  this->declare_parameter("max_hp", 400.0);
  this->declare_parameter("hp_threshold_ratio", 0.35);

  this->get_parameter("home_x", home_x_);
  this->get_parameter("home_y", home_y_);
  this->get_parameter("occupation_x", occupation_x_);
  this->get_parameter("occupation_y", occupation_y_);
  this->get_parameter("max_hp", max_hp_);
  this->get_parameter("hp_threshold_ratio", hp_threshold_ratio_);

  hp_threshold_ = max_hp_ * hp_threshold_ratio_;

  game_is_play_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/game/is_play", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      is_play_ = msg->data;
    });

  game_hp_sub_ = this->create_subscription<std_msgs::msg::Float32>(
    "/game/hp", 10,
    [this](const std_msgs::msg::Float32::SharedPtr msg) {
      current_hp_ = msg->data;
    });

  nav_to_pose_client_ = rclcpp_action::create_client<NavigateToPose>(
    this->get_node_base_interface(),
    this->get_node_graph_interface(),
    this->get_node_logging_interface(),
    this->get_node_waitables_interface(),
    "navigate_to_pose");

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  status_timer_ = this->create_wall_timer(500ms, [this]() {
    make_decision();

    std::string decision;
    if (!is_play_) {
      decision = "waiting (not started)";
    } else if (current_hp_ > 0 && current_hp_ < hp_threshold_) {
      decision = "HOME";
    } else if (current_hp_ >= hp_threshold_) {
      decision = "OCCUPATION_ZONE";
    } else {
      decision = "waiting (HP=0)";
    }

    double x = 0.0, y = 0.0;
    try {
      auto transform = tf_buffer_->lookupTransform("map", "chassis", tf2::TimePointZero);
      x = transform.transform.translation.x;
      y = transform.transform.translation.y;
    } catch (const tf2::TransformException & ex) {
    }

    std::cout << "pos=(" << x << "," << y << ")"
              << " HP=" << current_hp_ << "/" << max_hp_
              << " is_play=" << (is_play_ ? "true" : "false")
              << " should_go=" << decision
              << std::endl;
  });
}

void GameDecisionNode::make_decision()
{
  if (!is_play_) {
    std::cout << "[DECISION] Game not started, doing nothing" << std::endl;
    return;
  }

  if (current_hp_ > 0 && current_hp_ < hp_threshold_) {
    std::cout << "[DECISION] Game started, HP low -> go HOME" << std::endl;
    navigate_to(home_x_, home_y_, "home");
  } else if (current_hp_ >= hp_threshold_) {
    std::cout << "[DECISION] Game started, HP OK -> go OCCUPATION ZONE" << std::endl;
    navigate_to(occupation_x_, occupation_y_, "occupation_zone");
  } else {
    std::cout << "[DECISION] Game started, HP=0 -> doing nothing" << std::endl;
  }
}

void GameDecisionNode::navigate_to(double x, double y, const std::string & goal_name)
{
  std::cout << "[NAV] Attempting to go to " << goal_name << " at (" << x << "," << y << ")" << std::endl;

  if (current_goal_ == goal_name && navigation_active_) {
    std::cout << "[NAV] Already heading to " << goal_name << ", skipping" << std::endl;
    return;
  }

  std::cout << "[NAV] Sending new goal: " << goal_name << std::endl;
  current_goal_ = goal_name;
  navigation_active_ = true;

  auto pose = geometry_msgs::msg::PoseStamped();
  pose.header.stamp = this->get_clock()->now();
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.w = 1.0;

  if (!nav_to_pose_client_->wait_for_action_server(3s)) {
    std::cout << "[NAV] ERROR: Action server not available!" << std::endl;
    navigation_active_ = false;
    current_goal_ = "";
    return;
  }
  std::cout << "[NAV] Action server connected" << std::endl;

  auto goal_msg = NavigateToPose::Goal();
  goal_msg.pose = pose;

  auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    [this](const GoalHandleNavigateToPose::SharedPtr & goal_handle) {
      if (!goal_handle) {
        std::cout << "[NAV] ERROR: Goal rejected by server!" << std::endl;
        navigation_active_ = false;
        current_goal_ = "";
      } else {
        std::cout << "[NAV] Goal accepted by server!" << std::endl;
      }
    };
  send_goal_options.result_callback =
    [this](const GoalHandleNavigateToPose::WrappedResult & result) {
      std::cout << "[NAV] Goal result received, code=" << static_cast<int>(result.code) << std::endl;
      navigation_active_ = false;
      current_goal_ = "";
    };

  nav_to_pose_client_->async_send_goal(goal_msg, send_goal_options);
  std::cout << "[NAV] Goal sent asynchronously" << std::endl;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GameDecisionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}