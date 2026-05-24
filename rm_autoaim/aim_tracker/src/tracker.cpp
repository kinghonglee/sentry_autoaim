// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include "aim_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <cfloat>
#include <memory>
#include <string>

namespace rm_autoaim
{
Tracker::Tracker(double max_match_distance, double max_match_yaw_diff_)
: tracker_state(LOST),
  tracked_id(std::string("")),
  measurement(Eigen::VectorXd::Zero(4)),
  target_state(Eigen::VectorXd::Zero(9)),
  max_match_distance_(max_match_distance),
  max_match_yaw_diff_(max_match_yaw_diff_)
{
}

void Tracker::init(const Aims::SharedPtr & aims_msg)
{
  if (aims_msg->aims.empty()) {
    return;
  }

  // Simply choose the aim that is closest to image center
  double min_distance = DBL_MAX;
  tracked_aim = aims_msg->aims[0];
  for (const auto & aim : aims_msg->aims) {
    if (aim.distance_to_image_center < min_distance) {
      min_distance = aim.distance_to_image_center;
      tracked_aim = aim;
    }
  }

  initEKF(tracked_aim);
  RCLCPP_DEBUG(rclcpp::get_logger("aim_tracker"), "Init EKF!");

  tracked_id = tracked_aim.number;
  tracker_state = DETECTING;

  change_count_ = 0;
  change_thres = 20;

  updateAimsNum(tracked_aim);
}

void Tracker::initChange(const Aim & aim_msg)
{
  initEKF(aim_msg);
  RCLCPP_DEBUG(rclcpp::get_logger("aim_tracker"), "Init EKF!");

  tracked_id = aim_msg.number;
  tracker_state = DETECTING;

  change_count_ = 0;
  change_thres = 20;

  updateAimsNum(aim_msg);
}

void Tracker::update(const Aims::SharedPtr & aims_msg)
{
  // KF predict
  Eigen::VectorXd ekf_prediction = ekf.predict();
  RCLCPP_DEBUG(rclcpp::get_logger("aim_tracker"), "EKF predict");

  bool matched = false;
  // Use KF prediction as default target state if no matched aim is found
  target_state = ekf_prediction;

  if (!aims_msg->aims.empty()) {
    // Find the closest aim with the same id
    Aim same_id_aim;
    int same_id_aims_count = 0;
    auto predicted_position = getAimPositionFromState(ekf_prediction);
    double min_position_diff = DBL_MAX;
    double diff_min_position_diff = DBL_MAX;
    double yaw_diff = DBL_MAX;
    int diff_count = 0;
    Aim diff_tracked_aim;
    for (const auto & aim : aims_msg->aims) {
      // Only consider aims with the same id
      if (aim.number == tracked_id) {
        same_id_aim = aim;
        same_id_aims_count++;
        // Calculate the difference between the predicted position and the current aim position
        auto p = aim.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();
        if (position_diff < min_position_diff) {
          // Find the closest aim
          min_position_diff = position_diff;
          yaw_diff = abs(orientationToYaw(aim.pose.orientation) - ekf_prediction(6));
          tracked_aim = aim;
        }
      } else if (tracker_state == CHANGE_TARGET) {
        // Count diff_aim
        diff_count += 1;
        // Calculate the difference between the predicted position and the current aim position
        auto p = aim.pose.position;
        Eigen::Vector3d position_vec(p.x, p.y, p.z);
        double position_diff = (predicted_position - position_vec).norm();
        if (position_diff < diff_min_position_diff) {
          // Find the closest aim
          diff_min_position_diff = position_diff;
          diff_tracked_aim = aim;
        }
      }
    }
    if (diff_count != 0) {
      initChange(diff_tracked_aim);
      return;
    }

    // Store tracker info
    info_position_diff = min_position_diff;
    info_yaw_diff = yaw_diff;

    // Check if the distance and yaw difference of closest aim are within the threshold
    if (min_position_diff < max_match_distance_ && yaw_diff < max_match_yaw_diff_) {
      // Matched aim found
      matched = true;
      auto p = tracked_aim.pose.position;
      // Update EKF
      double measured_yaw = orientationToYaw(tracked_aim.pose.orientation);
      measurement = Eigen::Vector4d(p.x, p.y, p.z, measured_yaw);
      target_state = ekf.update(measurement);
      RCLCPP_DEBUG(rclcpp::get_logger("aim_tracker"), "EKF update");
    } else if (same_id_aims_count == 1 && yaw_diff > max_match_yaw_diff_) {
      // Matched aim not found, but there is only one aim with the same id
      // and yaw has jumped, take this case as the target is spinning and aim jumped
      handleAimJump(same_id_aim);
    } else {
      // No matched aim found
      RCLCPP_WARN(rclcpp::get_logger("aim_tracker"), "No matched aim found!");
    }
  }

  // Prevent radius from spreading
  if (target_state(8) < 0.12) {
    target_state(8) = 0.12;
    ekf.setState(target_state);
  } else if (target_state(8) > 0.4) {
    target_state(8) = 0.4;
    ekf.setState(target_state);
  }

  // Tracking state machine
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_++;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_count_++;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  } else if (tracker_state == CHANGE_TARGET) {
    if (change_count_ > change_thres) {
      tracker_state = TRACKING;
      change_count_ = 0;
    } else {
      change_count_++;
    }
  }
}

void Tracker::initEKF(const Aim & a)
{
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;
  last_yaw_ = 0;
  double yaw = orientationToYaw(a.pose.orientation);

  // Set initial position at 0.2m behind the target
  target_state = Eigen::VectorXd::Zero(9);
  double r = 0.2;
  double xc = xa + r * cos(yaw);
  double yc = ya + r * sin(yaw);
  dz = 0, another_r = r;
  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r;

  ekf.setState(target_state);
}

void Tracker::updateAimsNum(const Aim & aim)
{
  if (aim.type == "large" && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
    tracked_aims_num = AimsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_aims_num = AimsNum::OUTPOST_3;
  } else {
    tracked_aims_num = AimsNum::NORMAL_4;
  }
}

void Tracker::handleAimJump(const Aim & current_aim)
{
  double yaw = orientationToYaw(current_aim.pose.orientation);
  target_state(6) = yaw;
  updateAimsNum(current_aim);
  // Only 4 aims has 2 radius and height
  if (tracked_aims_num == AimsNum::NORMAL_4) {
    dz = target_state(4) - current_aim.pose.position.z;
    target_state(4) = current_aim.pose.position.z;
    std::swap(target_state(8), another_r);
  }
  RCLCPP_WARN(rclcpp::get_logger("aim_tracker"), "Aim jump!");

  // If position difference is larger than max_match_distance_,
  // take this case as the ekf diverged, reset the state
  auto p = current_aim.pose.position;
  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getAimPositionFromState(target_state);
  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = target_state(8);
    target_state(0) = p.x + r * cos(yaw);  // xc
    target_state(1) = 0;                   // vxc
    target_state(2) = p.y + r * sin(yaw);  // yc
    target_state(3) = 0;                   // vyc
    target_state(4) = p.z;                 // za
    target_state(5) = 0;                   // vza
    RCLCPP_ERROR(rclcpp::get_logger("aim_tracker"), "Reset State!");
  }

  ekf.setState(target_state);
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion & q)
{
  // Get aim yaw
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  // Make yaw change continuous (-pi~pi to -inf~inf)
  yaw = last_yaw_ + angles::shortest_angular_distance(last_yaw_, yaw);
  last_yaw_ = yaw;
  return yaw;
}

Eigen::Vector3d Tracker::getAimPositionFromState(const Eigen::VectorXd & x)
{
  // Calculate predicted position of the current aim
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6), r = x(8);
  double xa = xc - r * cos(yaw);
  double ya = yc - r * sin(yaw);
  return Eigen::Vector3d(xa, ya, za);
}

}  // namespace rm_autoaim
