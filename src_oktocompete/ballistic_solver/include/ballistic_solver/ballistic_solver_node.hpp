#ifndef BALLISTIC_SOLVER_BALLISTIC_SOLVER_NODE_HPP_
#define BALLISTIC_SOLVER_BALLISTIC_SOLVER_NODE_HPP_

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "aim_msg/msg/target.hpp"
#include "aim_msg/msg/time_info.hpp"

#include <memory>
#include <mutex>
#include <vector>

namespace ballistic_solver
{

struct BallisticParams
{
  double bullet_speed = 28.0;
  double gravity = 9.8;
  double image_delay = 0.04;
  double gimbal_delay = 0.02;
  double total_delay = 0.06;
  double bullet_compensation_coef = 1.0;
  double temperature_compensation = 0.0;
  double barometric_compensation = 0.0;
  double wind_compensation_factor = 0.0;
  double ballistic_k = 0.0;
  double ballistic_c = 0.0;
  double timestamp_offset = 0.0;
  double camera_yaw_offset = 0.0;
  double camera_pitch_offset = 0.0;
  double camera_height_offset = 0.0;

  bool use_tf_transform = true;
  std::string target_frame = "gimbal_link";
  std::string source_frame = "camera_optical_frame";

  std::vector<double> yaw_offset_distances;
  std::vector<double> yaw_offset_values;

  std::vector<double> pitch_offset_distances;
  std::vector<double> pitch_offset_values;

  double lateral_prediction_factor = 1.5;
  double rotational_prediction_factor = 2.0;
  double max_prediction_time = 0.3;
  bool enable_extra_prediction = true;
  bool velocity_is_absolute = false;
};

class BallisticSolverNode : public rclcpp::Node
{
public:
  explicit BallisticSolverNode(const rclcpp::NodeOptions & options);
  ~BallisticSolverNode() override = default;

private:
  void syncCallback(
    const aim_msg::msg::Target::ConstSharedPtr & target_msg,
    const aim_msg::msg::TimeInfo::ConstSharedPtr & time_info_msg);
  void computeBallistic();
  void publishGimbalTf(float pitch, float yaw);
  geometry_msgs::msg::Point transformToBarrel(const geometry_msgs::msg::Point & point);
  geometry_msgs::msg::Vector3 transformVelocityToBarrel(const geometry_msgs::msg::Vector3 & velocity);
  double calculatePitch(double x, double y, double z, double vx, double vy, double vz);
  double calculateYaw(double x, double y);
  double calculateFireExpectation(double pitch, double yaw, double distance);
  bool shouldFire(double pitch, double yaw, double expectation);
  void declareParams();
  double applyGravityCompensation(double pitch, double dz);
  double applyTemperatureCompensation(double pitch);
  double applyBarometricCompensation(double pitch);
  double applyWindCompensation(double pitch, double vy);
  double getDistanceBasedYawOffset(double distance);
  double getDistanceBasedPitchOffset(double distance);
  double getArrayBasedYawOffset(double distance);
  double getArrayBasedPitchOffset(double distance);

  rclcpp::Subscription<aim_msg::msg::Target>::SharedPtr target_sub_;
  rclcpp::Subscription<aim_msg::msg::TimeInfo>::SharedPtr time_info_sub_;

  typedef message_filters::sync_policies::ApproximateTime<
    aim_msg::msg::Target, aim_msg::msg::TimeInfo> AimSyncPolicy;
  typedef message_filters::Synchronizer<AimSyncPolicy> AimSync;
  std::shared_ptr<AimSync> aim_sync_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr fire_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tracking_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr aim_point_pub_;
  rclcpp::Publisher<aim_msg::msg::TimeInfo>::SharedPtr time_info_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr task_mode_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr aiming_point_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex data_mutex_;
  aim_msg::msg::Target::SharedPtr current_target_;
  aim_msg::msg::TimeInfo::SharedPtr current_time_info_;

  BallisticParams params_;
  rclcpp::Time last_update_time_;
};

}  // namespace ballistic_solver

#endif  // BALLISTIC_SOLVER_BALLISTIC_SOLVER_NODE_HPP_
