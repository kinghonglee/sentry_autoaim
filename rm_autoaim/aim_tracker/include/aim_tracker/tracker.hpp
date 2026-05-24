// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#ifndef AIM_PROCESSOR__TRACKER_HPP_
#define AIM_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// STD
#include <memory>
#include <string>

#include "aim_tracker/extended_kalman_filter.hpp"
#include "aim_msg/msg/aims.hpp"
#include "aim_msg/msg/target.hpp"

namespace rm_autoaim
{

enum class AimsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

class Tracker
{
public:
  Tracker(double max_match_distance, double max_match_yaw_diff_);

  using Aims = aim_msg::msg::Aims;
  using Aim = aim_msg::msg::Aim;

  void init(const Aims::SharedPtr & aims_msg);

  void update(const Aims::SharedPtr & aims_msg);

  void adaptAngularVelocity(const double & duration);

  ExtendedKalmanFilter ekf;

  int tracking_thres;
  int lost_thres;
  int change_thres;

  enum State {
    LOST,
    DETECTING,
    TRACKING,
    TEMP_LOST,
    CHANGE_TARGET,
  } tracker_state;

  std::string tracked_id;
  std::string last_tracked_id;
  Aim tracked_aim;
  AimsNum tracked_aims_num;

  double info_position_diff;
  double info_yaw_diff;

  Eigen::VectorXd measurement;

  Eigen::VectorXd target_state;

  // To store another pair of aims message
  double dz, another_r;

private:
  void initEKF(const Aim & a);

  void initChange(const Aim & aim_msg);

  void updateAimsNum(const Aim & a);

  void handleAimJump(const Aim & a);

  double orientationToYaw(const geometry_msgs::msg::Quaternion & q);

  Eigen::Vector3d getAimPositionFromState(const Eigen::VectorXd & x);

  double max_match_distance_;

  double max_match_yaw_diff_;

  int detect_count_;
  int lost_count_;
  int change_count_;

  double last_yaw_;
};

}  // namespace rm_autoaim

#endif  // AIM_PROCESSOR__TRACKER_HPP_
