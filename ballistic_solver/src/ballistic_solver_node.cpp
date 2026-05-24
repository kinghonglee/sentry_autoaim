#include "ballistic_solver/ballistic_solver_node.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <cmath>
#include <algorithm>

namespace ballistic_solver
{

BallisticSolverNode::BallisticSolverNode(const rclcpp::NodeOptions & options)
: Node("ballistic_solver", options)
{
  RCLCPP_INFO(get_logger(), "Start Ballistic Solver Node!");

  declareParams();

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  target_pitch_pub_ = create_publisher<std_msgs::msg::Float64>("/ballistic/target_pitch", 10);
  target_yaw_pub_ = create_publisher<std_msgs::msg::Float64>("/ballistic/target_yaw", 10);
  fire_pub_ = create_publisher<std_msgs::msg::Bool>("/ballistic/fire", 10);
  tracking_pub_ = create_publisher<std_msgs::msg::Bool>("/ballistic/tracking", 10);
  aim_point_pub_ = create_publisher<geometry_msgs::msg::Point>("/ballistic/aim_point", 10);
  time_info_pub_ = create_publisher<aim_msg::msg::TimeInfo>("/time_info/ballistic", 10);
  task_mode_pub_ = create_publisher<std_msgs::msg::String>("/task_mode", 10);
  aiming_point_pub_ = create_publisher<visualization_msgs::msg::Marker>("/aiming_point", 10);

  target_sub_ = create_subscription<aim_msg::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS(),
    [this](const aim_msg::msg::Target::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      current_target_ = msg;
    });

  time_info_sub_ = create_subscription<aim_msg::msg::TimeInfo>(
    "/time_info/serial", rclcpp::SensorDataQoS(),
    [this](const aim_msg::msg::TimeInfo::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      current_time_info_ = msg;
    });

  timer_ = create_wall_timer(
    std::chrono::milliseconds(10),
    [this]() { computeBallistic(); });
}

void BallisticSolverNode::declareParams()
{
  params_.bullet_speed = declare_parameter<double>("bullet_speed", 28.0);
  params_.gravity = declare_parameter<double>("gravity", 9.8);
  params_.image_delay = declare_parameter<double>("image_delay", 0.04);
  params_.gimbal_delay = declare_parameter<double>("gimbal_delay", 0.02);
  params_.total_delay = declare_parameter<double>("total_delay", 0.06);
  params_.bullet_compensation_coef = declare_parameter<double>("bullet_compensation_coef", 1.0);
  params_.temperature_compensation = declare_parameter<double>("temperature_compensation", 0.0);
  params_.barometric_compensation = declare_parameter<double>("barometric_compensation", 0.0);
  params_.wind_compensation_factor = declare_parameter<double>("wind_compensation_factor", 0.0);
  params_.ballistic_k = declare_parameter<double>("ballistic_k", 0.0);
  params_.ballistic_c = declare_parameter<double>("ballistic_c", 0.0);
  params_.timestamp_offset = declare_parameter<double>("timestamp_offset", 0.0);
  params_.camera_yaw_offset = declare_parameter<double>("camera_yaw_offset", 0.0);
  params_.camera_pitch_offset = declare_parameter<double>("camera_pitch_offset", 0.0);
  params_.camera_height_offset = declare_parameter<double>("camera_height_offset", 0.0);
  params_.use_tf_transform = declare_parameter<bool>("use_tf_transform", false);
  params_.target_frame = declare_parameter<std::string>("target_frame", "gimbal_link");
  params_.source_frame = declare_parameter<std::string>("source_frame", "camera_optical_frame");

  params_.yaw_offset_distances = declare_parameter<std::vector<double>>("yaw_offset_distances", {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0});
  params_.yaw_offset_values = declare_parameter<std::vector<double>>("yaw_offset_values", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  params_.pitch_offset_distances = declare_parameter<std::vector<double>>("pitch_offset_distances", {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0});
  params_.pitch_offset_values = declare_parameter<std::vector<double>>("pitch_offset_values", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  params_.lateral_prediction_factor = declare_parameter<double>("lateral_prediction_factor", 1.5);
  params_.rotational_prediction_factor = declare_parameter<double>("rotational_prediction_factor", 2.0);
  params_.max_prediction_time = declare_parameter<double>("max_prediction_time", 0.3);
  params_.enable_extra_prediction = declare_parameter<bool>("enable_extra_prediction", true);
  params_.velocity_is_absolute = declare_parameter<bool>("velocity_is_absolute", false);
}

geometry_msgs::msg::Point BallisticSolverNode::transformToBarrel(
  const geometry_msgs::msg::Point & point)
{
  geometry_msgs::msg::Point transformed_point = point;

  if (params_.use_tf_transform) {
    try {
      geometry_msgs::msg::PointStamped point_stamped;
      point_stamped.header.stamp = this->now();
      point_stamped.header.frame_id = params_.source_frame;
      point_stamped.point = point;

      auto transform = tf_buffer_->lookupTransform(
        params_.target_frame,
        params_.source_frame,
        tf2::TimePoint());

      geometry_msgs::msg::PointStamped transformed_stamped;
      tf2::doTransform(point_stamped, transformed_stamped, transform);
      transformed_point = transformed_stamped.point;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Could not transform from %s to %s: %s",
                           params_.source_frame.c_str(),
                           params_.target_frame.c_str(),
                           ex.what());
    }
  }

  return transformed_point;
}

geometry_msgs::msg::Vector3 BallisticSolverNode::transformVelocityToBarrel(
  const geometry_msgs::msg::Vector3 & velocity)
{
  geometry_msgs::msg::Vector3 transformed_vel = velocity;

  if (params_.use_tf_transform) {
    try {
      geometry_msgs::msg::Vector3Stamped vel_stamped, transformed_vel_stamped;
      vel_stamped.header.stamp = this->now();
      vel_stamped.header.frame_id = params_.source_frame;
      vel_stamped.vector = velocity;

      auto transform = tf_buffer_->lookupTransform(
        params_.target_frame,
        params_.source_frame,
        tf2::TimePoint());

      tf2::doTransform(vel_stamped, transformed_vel_stamped, transform);
      transformed_vel = transformed_vel_stamped.vector;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Could not transform velocity: %s", ex.what());
    }
  }

  return transformed_vel;
}

double BallisticSolverNode::applyGravityCompensation(double pitch, double dz)
{
  double gravity_comp = atan2(params_.gravity * dz, params_.bullet_speed * params_.bullet_speed);
  return gravity_comp;
}

double BallisticSolverNode::applyTemperatureCompensation(double pitch)
{
  double temp_factor = params_.temperature_compensation * 0.001;
  return temp_factor;
}

double BallisticSolverNode::applyBarometricCompensation(double pitch)
{
  double baro_factor = params_.barometric_compensation * 0.001;
  return baro_factor;
}

double BallisticSolverNode::applyWindCompensation(double pitch, double vy)
{
  double wind_comp = params_.wind_compensation_factor * vy / params_.bullet_speed;
  return wind_comp;
}

double BallisticSolverNode::getDistanceBasedYawOffset(double distance)
{
  auto& distances = params_.yaw_offset_distances;
  auto& values = params_.yaw_offset_values;

  if (distances.empty() || values.empty() || distances.size() != values.size()) {
    return 0.0;
  }

  if (distance <= distances.front()) {
    return values.front();
  }
  if (distance >= distances.back()) {
    return values.back();
  }

  for (size_t i = 1; i < distances.size(); ++i) {
    if (distance <= distances[i]) {
      double t = (distance - distances[i-1]) / (distances[i] - distances[i-1]);
      return values[i-1] + t * (values[i] - values[i-1]);
    }
  }
  return values.back();
}

double BallisticSolverNode::getDistanceBasedPitchOffset(double distance)
{
  auto& distances = params_.pitch_offset_distances;
  auto& values = params_.pitch_offset_values;

  if (distances.empty() || values.empty() || distances.size() != values.size()) {
    return 0.0;
  }

  if (distance <= distances.front()) {
    return values.front();
  }
  if (distance >= distances.back()) {
    return values.back();
  }

  for (size_t i = 1; i < distances.size(); ++i) {
    if (distance <= distances[i]) {
      double t = (distance - distances[i-1]) / (distances[i] - distances[i-1]);
      return values[i-1] + t * (values[i] - values[i-1]);
    }
  }
  return values.back();
}

double BallisticSolverNode::getArrayBasedYawOffset(double distance)
{
  return getDistanceBasedYawOffset(distance);
}

double BallisticSolverNode::getArrayBasedPitchOffset(double distance)
{
  return getDistanceBasedPitchOffset(distance);
}

double BallisticSolverNode::calculatePitch(
  double x, double y, double z,
  double vx, double vy, double vz)
{
  double distance_xy = std::sqrt(x * x + y * y);

  // ===== 迭代飞行时间求解 =====
  // 一次近似：fly_time ≈ distance / v_bullet，未考虑重力下坠导致的实际飞行距离变化
  // 迭代法：考虑重力下坠后，实际飞行距离 > 水平距离，fly_time 应更大
  // 迭代 2-3 次即可收敛
  double v_bullet = params_.bullet_speed * params_.bullet_compensation_coef;
  double fly_time = distance_xy / v_bullet;  // 初值：一次近似

  const int max_iter = 3;
  const double converge_eps = 1e-4;  // 收敛阈值 0.1ms
  for (int i = 0; i < max_iter; ++i) {
    // 考虑重力下坠后的实际落点高度偏移
    double drop = 0.5 * params_.gravity * fly_time * fly_time;
    // 弹丸实际飞行的直线距离（水平距离 + 高度修正）
    double actual_distance = std::sqrt(distance_xy * distance_xy + (z + drop) * (z + drop));
    double fly_time_new = actual_distance / v_bullet;

    // 检查收敛
    if (std::abs(fly_time_new - fly_time) < converge_eps) {
      fly_time = fly_time_new;
      break;
    }
    fly_time = fly_time_new;
  }
  // ===== 迭代求解结束 =====

  double drop_distance = 0.5 * params_.gravity * fly_time * fly_time;

  double height_diff = z;
  double gravity_comp = 0.0;
  if (distance_xy > 0.1) {
    gravity_comp = atan2(height_diff + drop_distance, distance_xy) - atan2(z, distance_xy);
  }

  double velocity_sq = vx * vx + vy * vy + vz * vz;
  double drag_coef = 0.01;
  double air_resistance_comp = drag_coef * velocity_sq /
    (2.0 * params_.bullet_speed * params_.bullet_speed) * (z > 0 ? 1 : -1);

  double temp_comp = applyTemperatureCompensation(0.0);
  double baro_comp = applyBarometricCompensation(0.0);
  double wind_comp = applyWindCompensation(0.0, vy);

  double pitch_basic = atan2(z, distance_xy);
  double pitch_final = pitch_basic + gravity_comp + air_resistance_comp +
                       temp_comp + baro_comp + wind_comp;

  double k = params_.ballistic_k;
  double c = params_.ballistic_c;
  if (k != 0.0 || c != 0.0) {
    double ballistic_correction = k * std::pow(distance_xy, c);
    pitch_final += ballistic_correction;
  }

  return pitch_final;
}

double BallisticSolverNode::calculateYaw(double x, double y)
{
  double yaw = atan2(y, x);
  double wind_comp = applyWindCompensation(yaw, y);
  return yaw + wind_comp;
}

double BallisticSolverNode::calculateFireExpectation(double pitch, double yaw, double distance)
{
  double pitch_weight = 0.4;
  double yaw_weight = 0.4;
  double distance_weight = 0.2;

  double pitch_threshold = 0.35;
  double yaw_threshold = 0.5;
  double optimal_distance = 3.0;

  double pitch_score = 1.0 - std::min(std::abs(pitch) / pitch_threshold, 1.0);

  double yaw_score = 1.0 - std::min(std::abs(yaw) / yaw_threshold, 1.0);

  double distance_score = 1.0;
  if (distance > 0.1) {
    double distance_ratio = optimal_distance / distance;
    distance_score = std::clamp(distance_ratio, 0.0, 1.0);
  }

  double expectation = pitch_weight * pitch_score +
                      yaw_weight * yaw_score +
                      distance_weight * distance_score;

  return std::clamp(expectation, 0.0, 1.0);
}

bool BallisticSolverNode::shouldFire(double pitch, double yaw, double expectation)
{
  double fire_threshold = 0.5;

  if (!std::isfinite(pitch) || !std::isfinite(yaw)) {
    return false;
  }

  if (expectation < fire_threshold) {
    return false;
  }

  return true;
}

void BallisticSolverNode::publishGimbalTf(float pitch, float yaw)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->now() - rclcpp::Duration::from_seconds(params_.timestamp_offset);
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "gimbal_yaw";
  tf2::Quaternion q;
  q.setRPY(0.0, pitch, yaw);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}

void BallisticSolverNode::computeBallistic()
{
  std::lock_guard<std::mutex> lock(data_mutex_);

  if (!current_target_ || !current_target_->tracking) {
    std_msgs::msg::Bool fire_msg;
    fire_msg.data = false;
    fire_pub_->publish(fire_msg);
    std_msgs::msg::Bool tracking_msg;
    tracking_msg.data = false;
    tracking_pub_->publish(tracking_msg);
    return;
  }

  geometry_msgs::msg::Point target_pos;
  target_pos.x = current_target_->position.x;
  target_pos.y = current_target_->position.y;
  target_pos.z = current_target_->position.z;

  geometry_msgs::msg::Vector3 target_vel;
  target_vel.x = current_target_->velocity.x;
  target_vel.y = current_target_->velocity.y;
  target_vel.z = current_target_->velocity.z;

  double x = target_pos.x;
  double y = target_pos.y;
  double z = target_pos.z;
  double vx = target_vel.x;
  double vy = target_vel.y;
  double vz = target_vel.z;

  double total_delay = params_.total_delay;

  double distance_xy = std::sqrt(x * x + y * y);
  double fly_time = distance_xy / params_.bullet_speed;

  double v_yaw = current_target_->v_yaw;

  double delay = total_delay;
  if (params_.enable_extra_prediction) {
    delay = delay * params_.lateral_prediction_factor;
  }

  double total_prediction_time = delay + fly_time;
  total_prediction_time = std::min(total_prediction_time, params_.max_prediction_time);

  double pred_yaw_rotation = v_yaw * total_prediction_time;

  double cos_yaw = std::cos(pred_yaw_rotation);
  double sin_yaw = std::sin(pred_yaw_rotation);

  double pred_x, pred_y, pred_z;

  if (params_.velocity_is_absolute) {
    double rotated_x = x * cos_yaw - y * sin_yaw;
    double rotated_y = x * sin_yaw + y * cos_yaw;
    // 修复：平移预测必须用 total_prediction_time（delay + fly_time），不能只用 delay
    pred_x = rotated_x + vx * total_prediction_time;
    pred_y = rotated_y + vy * total_prediction_time;
    pred_z = z + vz * total_prediction_time;
  } else {
    // 修复：平移预测必须用 total_prediction_time（delay + fly_time），不能只用 delay
    double temp_x = x + vx * total_prediction_time;
    double temp_y = y + vy * total_prediction_time;
    double temp_z = z + vz * total_prediction_time;
    pred_x = temp_x * cos_yaw - temp_y * sin_yaw;
    pred_y = temp_x * sin_yaw + temp_y * cos_yaw;
    pred_z = temp_z;
  }

  double target_pitch = calculatePitch(pred_x, pred_y, pred_z, vx, vy, vz);
  double target_yaw = calculateYaw(pred_x, pred_y);

  double distance = std::sqrt(pred_x * pred_x + pred_y * pred_y);

  target_pitch += params_.camera_pitch_offset + getDistanceBasedPitchOffset(distance);
  target_yaw += params_.camera_yaw_offset + getDistanceBasedYawOffset(distance);
  z += params_.camera_height_offset;

  // 注意：重力补偿已在 calculatePitch() 中完成（drop_distance + gravity_comp）
  // 原代码此处又叠加了 applyGravityCompensation()，导致重力补偿两次
  // 删除重复的重力补偿
  // double dz = current_target_->dz;
  // double dz_compensation = applyGravityCompensation(target_pitch, dz);
  // target_pitch += dz_compensation * 0.5;

  double expectation = calculateFireExpectation(target_pitch, target_yaw, distance);
  bool should_fire = shouldFire(target_pitch, target_yaw, expectation);

  double camera_pitch_offset = params_.camera_pitch_offset;
  double camera_yaw_offset = params_.camera_yaw_offset;
  double distance_pitch_offset = getDistanceBasedPitchOffset(distance);
  double distance_yaw_offset = getDistanceBasedYawOffset(distance);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "[Ballistic] pitch=%.4f[deg], yaw=%.4f[deg], pitch_offset=%.4f, yaw_offset=%.4f, pred_time=%.4f",
      target_pitch * 180.0 / M_PI, target_yaw * 180.0 / M_PI,
      camera_pitch_offset + distance_pitch_offset,
      camera_yaw_offset + distance_yaw_offset,
      total_prediction_time);

  std_msgs::msg::Float64 pitch_msg;
  pitch_msg.data = target_pitch;
  target_pitch_pub_->publish(pitch_msg);

  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = target_yaw;
  target_yaw_pub_->publish(yaw_msg);

  std_msgs::msg::Bool fire_msg;
  fire_msg.data = should_fire;
  fire_pub_->publish(fire_msg);

  std_msgs::msg::Bool tracking_msg;
  tracking_msg.data = current_target_->tracking;
  tracking_pub_->publish(tracking_msg);

  geometry_msgs::msg::Point aim_point;
  aim_point.x = pred_x;
  aim_point.y = pred_y;
  aim_point.z = pred_z;
  aim_point_pub_->publish(aim_point);

  aim_msg::msg::TimeInfo time_info;
  time_info.header.stamp = this->now() - rclcpp::Duration::from_seconds(params_.timestamp_offset);
  time_info.time = current_time_info_ ? current_time_info_->time : 0;
  time_info_pub_->publish(time_info);

  visualization_msgs::msg::Marker aiming_point;
  aiming_point.header.stamp = this->now();
  aiming_point.header.frame_id = "gimbal_yaw";
  aiming_point.ns = "aiming_point";
  aiming_point.type = visualization_msgs::msg::Marker::SPHERE;
  aiming_point.action = visualization_msgs::msg::Marker::ADD;
  aiming_point.scale.x = aiming_point.scale.y = aiming_point.scale.z = 0.12;
  aiming_point.color.r = 1.0;
  aiming_point.color.g = 1.0;
  aiming_point.color.b = 1.0;
  aiming_point.color.a = 1.0;
  aiming_point.lifetime = rclcpp::Duration::from_seconds(0.1);
  aiming_point.pose.position.x = pred_x;
  aiming_point.pose.position.y = pred_y;
  aiming_point.pose.position.z = pred_z;
  aiming_point_pub_->publish(aiming_point);

  last_update_time_ = this->now();
}

}  // namespace ballistic_solver

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(ballistic_solver::BallisticSolverNode)
