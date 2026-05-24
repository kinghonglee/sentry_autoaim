// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include "aim_tracker/tracker_node.hpp"

// STD
#include <cmath>
#include <memory>
#include <vector>

namespace rm_autoaim
{
aim_tracker_node::aim_tracker_node(const rclcpp::NodeOptions & options)
: Node("aim_tracker", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable aim distance in the XOY plane
  max_aim_distance_ = this->declare_parameter("max_aim_distance", 10.0);

  // Tracker
  double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.15);
  double max_match_yaw_diff_ = this->declare_parameter("tracker.max_match_yaw_diff", 1.0);
  tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff_);
  tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 5);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);

  // EKF
  // xa = x_aim, xc = x_robot_center
  // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r
  // measurement: xa, ya, za, yaw

  // 自适应速度阻尼参数
  alpha_min_ = this->declare_parameter("ekf.alpha_min", 0.7);
  alpha_max_ = this->declare_parameter("ekf.alpha_max", 0.97);
  acc_threshold_ = this->declare_parameter("ekf.acc_threshold", 5.0);
  velocity_decay_alpha_ = this->declare_parameter("ekf.velocity_decay_alpha", 0.9);  // 初始值/回退值

  // f - Process function（含自适应速度阻尼）
  // 注意：lambda 捕获 this，从 velocity_decay_alpha_ 成员变量读取当前帧的 alpha 值
  //       velocity_decay_alpha_ 在 aimsCallback 中每帧动态更新
  auto f = [this](const Eigen::VectorXd & x) {
    Eigen::VectorXd x_new = x;
    x_new(0) += x(1) * dt_;
    x_new(1) *= velocity_decay_alpha_;  // 自适应速度阻尼
    x_new(2) += x(3) * dt_;
    x_new(3) *= velocity_decay_alpha_;
    x_new(4) += x(5) * dt_;
    x_new(5) *= velocity_decay_alpha_;
    x_new(6) += x(7) * dt_;
    x_new(7) *= velocity_decay_alpha_;
    return x_new;
  };
  // J_f - Jacobian of process function（含自适应速度阻尼）
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(9, 9);
    double a = velocity_decay_alpha_;  // 自适应 alpha，每帧更新
    // clang-format off
    f <<  1,   dt_, 0,   0,   0,   0,   0,   0,   0,
          0,   a,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   1,   dt_, 0,   0,   0,   0,   0,
          0,   0,   0,   a,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   1,   dt_, 0,   0,   0,
          0,   0,   0,   0,   0,   a,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   1,   dt_, 0,
          0,   0,   0,   0,   0,   0,   0,   a,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   1;
    // clang-format on
    return f;
  };
  // h - Observation function
  auto h = [](const Eigen::VectorXd & x) {
    Eigen::VectorXd z(4);
    double xc = x(0), yc = x(2), yaw = x(6), r = x(8);
    z(0) = xc - r * cos(yaw);  // xa
    z(1) = yc - r * sin(yaw);  // ya
    z(2) = x(4);               // za
    z(3) = x(6);               // yaw
    return z;
  };
  // J_h - Jacobian of observation function
  auto j_h = [](const Eigen::VectorXd & x) {
    Eigen::MatrixXd h(4, 9);
    double yaw = x(6), r = x(8);
    // clang-format off
    //    xc   v_xc yc   v_yc za   v_za yaw         v_yaw r
    h <<  1,   0,   0,   0,   0,   0,   r*sin(yaw), 0,   -cos(yaw),
          0,   0,   1,   0,   0,   0,   -r*cos(yaw),0,   -sin(yaw),
          0,   0,   0,   0,   1,   0,   0,          0,   0,
          0,   0,   0,   0,   0,   0,   1,          0,   0;
    // clang-format on
    return h;
  };
  // update_Q - process noise covariance matrix
  s2qxyz_max_ = declare_parameter("ekf.sigma2_q_xyz_max", 0.1);
  s2qxyz_min_ = declare_parameter("ekf.sigma2_q_xyz_min", 0.05);
  s2qyaw_max_ = declare_parameter("ekf.sigma2_q_yaw_max", 10.0);
  s2qyaw_min_ = declare_parameter("ekf.sigma2_q_yaw_min", 5.0);
  s2qr_ = declare_parameter("ekf.sigma2_q_r", 80.0);
  auto u_q = [this](const Eigen::VectorXd & x_p) {
    double vx = x_p(1), vy = x_p(3), v_yaw = x_p(7);
    double dx = pow(pow(vx, 2) + pow(vy, 2), 0.5);
    double dy = abs(v_yaw);
    Eigen::MatrixXd q(9, 9);
    double x, y;
    x = exp(-dy) * (s2qxyz_max_ - s2qxyz_min_) + s2qxyz_min_;
    y = exp(-dx) * (s2qyaw_max_ - s2qyaw_min_) + s2qyaw_min_;
    double t = dt_, r = s2qr_;
    double q_x_x = pow(t, 4) / 4 * x, q_x_vx = pow(t, 3) / 2 * x, q_vx_vx = pow(t, 2) * x;
    double q_y_y = pow(t, 4) / 4 * y, q_y_vy = pow(t, 3) / 2 * x, q_vy_vy = pow(t, 2) * y;
    double q_r = pow(t, 4) / 4 * r;
    // clang-format off
    //    xc      v_xc    yc      v_yc    za      v_za    yaw     v_yaw   r
    q <<  q_x_x,  q_x_vx, 0,      0,      0,      0,      0,      0,      0,
          q_x_vx, q_vx_vx,0,      0,      0,      0,      0,      0,      0,
          0,      0,      q_x_x,  q_x_vx, 0,      0,      0,      0,      0,
          0,      0,      q_x_vx, q_vx_vx,0,      0,      0,      0,      0,
          0,      0,      0,      0,      q_x_x,  q_x_vx, 0,      0,      0,
          0,      0,      0,      0,      q_x_vx, q_vx_vx,0,      0,      0,
          0,      0,      0,      0,      0,      0,      q_y_y,  q_y_vy, 0,
          0,      0,      0,      0,      0,      0,      q_y_vy, q_vy_vy,0,
          0,      0,      0,      0,      0,      0,      0,      0,      q_r;
    // clang-format on
    return q;
  };
  // update_R - measurement noise covariance matrix
  r_xyz_factor = declare_parameter("ekf.r_xyz_factor", 0.05);
  r_yaw = declare_parameter("ekf.r_yaw", 0.02);
  auto u_r = [this](const Eigen::VectorXd & z) {
    Eigen::DiagonalMatrix<double, 4> r;
    double x = r_xyz_factor;
    // 趋零保护：近距离时 z 值小导致 R 趋近 0，EKF 过度信任测量
    r.diagonal() << std::max(abs(x * z[0]), 0.01),
                     std::max(abs(x * z[1]), 0.01),
                     std::max(abs(x * z[2]), 0.01),
                     r_yaw;
    return r;
  };
  // P - error estimate covariance matrix
  Eigen::DiagonalMatrix<double, 9> p0;
  p0.setIdentity();
  tracker_->ekf = ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, p0};

  // Reset tracker service
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/reset", [this](
                        const std_srvs::srv::Trigger::Request::SharedPtr,
                        std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::LOST;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Tracker reset!");
      return;
    });

  // Change target service
  change_target_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/change", [this](
                         const std_srvs::srv::Trigger::Request::SharedPtr,
                         std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::CHANGE_TARGET;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Target change!");
      return;
    });

  // Subscriber with tf2 message_filter
  // tf2 relevant
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  // Create the timer interface before call to waitForTransform,
  // to avoid a tf2_ros::CreateTimerInterfaceException exception
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // subscriber and filter
  aims_sub_.subscribe(this, "/detector/aims", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(
    aims_sub_, *tf2_buffer_, target_frame_, 30, this->get_node_logging_interface(),
    this->get_node_clock_interface(), std::chrono::duration<int>(2));//这里缓冲区开的比较大,后续性能强可以减小
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&aim_tracker_node::aimsCallback, this);

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<aim_msg::msg::TrackerInfo>("/tracker/info", 10);

  // Publisher
  target_pub_ = this->create_publisher<aim_msg::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  aim_marker_.ns = "aims";
  aim_marker_.type = visualization_msgs::msg::Marker::CUBE;
  aim_marker_.scale.x = 0.03;
  aim_marker_.scale.z = 0.125;
  aim_marker_.color.a = 1.0;
  aim_marker_.color.r = 1.0;
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);
}

void aim_tracker_node::aimsCallback(const aim_msg::msg::Aims::SharedPtr aims_msg)
{
  // Tranform aim position from image frame to world coordinate
  for (auto & aim : aims_msg->aims) {

    geometry_msgs::msg::PoseStamped ps;
    ps.header = aims_msg->header;
    ps.pose = aim.pose;
    try {
    // 使用 Foxy 明确支持的 4 参数重载：输入、输出、目标帧、超时
    aim.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    }
     catch (const tf2::ExtrapolationException & ex) {
      continue;
    }
  }
  // Filter abnormal aims
  aims_msg->aims.erase(
    std::remove_if(
      aims_msg->aims.begin(), aims_msg->aims.end(),
      [this](const aim_msg::msg::Aim & aim) {
        return abs(aim.pose.position.z) > 1.2 ||
               Eigen::Vector2d(aim.pose.position.x, aim.pose.position.y).norm() >
                 max_aim_distance_;
      }),
    aims_msg->aims.end());

  // Init message
  aim_msg::msg::TrackerInfo info_msg;
  aim_msg::msg::Target target_msg;
  rclcpp::Time time = aims_msg->header.stamp;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(aims_msg);
    target_msg.tracking = false;
    // 丢失目标时重置自适应 alpha 状态
    adaptive_alpha_initialized_ = false;
    velocity_decay_alpha_ = (alpha_min_ + alpha_max_) / 2.0;  // 重置为中值
  } else {
    dt_ = (time - last_time_).seconds();
    // dt 上限保护：丢帧时 dt 可能突增，导致 EKF 状态剧烈偏移
    dt_ = std::min(dt_, 0.02);
    tracker_->lost_thres = static_cast<int>(lost_time_thres_ / dt_);

    // ===== 自适应速度衰减 alpha 计算 =====
    // 核心：根据目标加速度幅值动态调节 alpha
    //   加速度大（目标急停/变向）→ alpha 小 → 快速衰减速度 → 避免预测飞走
    //   加速度小（目标匀速运动）→ alpha 大 → 保持速度估计 → 跟踪连续性好
    //
    // 注意：这里用的是上一帧 update() 后的 target_state，
    //       与更上一帧的 prev_vx_ 等做差分估计加速度，
    //       然后在当前帧的 tracker_->update() 中使用计算好的 alpha
    if (adaptive_alpha_initialized_ && dt_ > 1e-6) {
      const auto & state = tracker_->target_state;
      double vx = state(1);
      double vy = state(3);
      double vyaw = state(7);

      // 从 EKF 状态变化估计加速度
      double ax = (vx - prev_vx_) / dt_;
      double ay = (vy - prev_vy_) / dt_;
      double ayaw = (vyaw - prev_vyaw_) / dt_;

      // 加速度幅值（线加速度 + 角加速度折算）
      double acc_linear = std::sqrt(ax * ax + ay * ay);
      double acc_angular = std::abs(ayaw);
      // 角加速度折算为等效线加速度（乘以典型跟踪距离 3m）
      double acc_total = acc_linear + acc_angular * 3.0;

      // 平滑映射：acc → alpha
      double ratio = std::min(acc_total / acc_threshold_, 1.0);
      velocity_decay_alpha_ = alpha_max_ - ratio * (alpha_max_ - alpha_min_);
    }

    // 记录当前帧速度，供下一帧计算加速度
    {
      const auto & state = tracker_->target_state;
      prev_vx_ = state(1);
      prev_vy_ = state(3);
      prev_vyaw_ = state(7);
      adaptive_alpha_initialized_ = true;
    }
    // ===== 自适应 alpha 计算结束 =====

    tracker_->update(aims_msg);

    // 自适应 alpha 调试日志（限频输出，避免刷屏）
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
        "[AdaptiveAlpha] alpha=%.4f (range [%.2f, %.2f]), dt=%.4f",
        velocity_decay_alpha_, alpha_min_, alpha_max_, dt_);

    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = tracker_->info_yaw_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = tracker_->measurement(3);
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (
      tracker_->tracker_state == Tracker::TRACKING ||
      tracker_->tracker_state == Tracker::TEMP_LOST) {
      target_msg.tracking = true;
      // Fill target message
      const auto & state = tracker_->target_state;
      target_msg.id = tracker_->tracked_id;
      target_msg.aims_num = static_cast<int>(tracker_->tracked_aims_num);
      target_msg.position.x = state(0);
      target_msg.velocity.x = state(1);
      target_msg.position.y = state(2);
      target_msg.velocity.y = state(3);
      target_msg.position.z = state(4);
      target_msg.velocity.z = state(5);
      target_msg.yaw = state(6);
      target_msg.v_yaw = state(7);
      target_msg.radius_1 = state(8);
      target_msg.radius_2 = tracker_->another_r;
      target_msg.dz = tracker_->dz;
    } else if (tracker_->tracker_state == Tracker::CHANGE_TARGET) {
      target_msg.tracking = false;
    }
  }

  last_time_ = time;

  target_pub_->publish(target_msg);

  publishMarkers(target_msg);
}

void aim_tracker_node::publishMarkers(const aim_msg::msg::Target & target_msg)
{
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  aim_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1, r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y, za = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
    double dz = target_msg.dz;

    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = za + dz / 2;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);

    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    aim_marker_.action = visualization_msgs::msg::Marker::ADD;
    aim_marker_.scale.y = tracker_->tracked_aim.type == "small" ? 0.135 : 0.23;
    bool is_current_pair = true;
    size_t a_n = target_msg.aims_num;
    geometry_msgs::msg::Point p_a;
    double r = 0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + i * (2 * M_PI / a_n);
      // Only 4 aims has 2 radius and height
      if (a_n == 4) {
        r = is_current_pair ? r1 : r2;
        p_a.z = za + (is_current_pair ? 0 : dz);
        is_current_pair = !is_current_pair;
      } else {
        r = r1;
        p_a.z = za;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      aim_marker_.id = i;
      aim_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
      aim_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(aim_marker_);
    }
  } else {
    position_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;

    aim_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.emplace_back(aim_marker_);
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_pub_->publish(marker_array);
}

}  // namespace rm_autoaim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_autoaim::aim_tracker_node)
