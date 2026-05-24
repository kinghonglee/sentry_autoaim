// Copyright (C) 2024
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <aim_msg/msg/time_info.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <iomanip>
#include <sstream>
#include <chrono>
#include <cmath>

#include "rm_unified_serial/crc.hpp"
#include "rm_unified_serial/packet.hpp"
#include "rm_unified_serial/rm_unified_serial_node.hpp"

namespace rm_unified_serial
{

UnifiedSerialNode::UnifiedSerialNode(const rclcpp::NodeOptions & options)
: Node("rm_unified_serial", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start Unified Serial Node!");

  getParams();

  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  use_lio_ = this->declare_parameter("use_lio", false);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  latency_pub_ = create_publisher<std_msgs::msg::Float64>("/latency", 10);
  task_pub_ = create_publisher<std_msgs::msg::String>("/task_mode", 10);
  aim_time_info_pub_ = create_publisher<aim_msg::msg::TimeInfo>("/time_info/serial", 10);
  record_controller_pub_ = create_publisher<std_msgs::msg::String>("/record_controller", 10);
  game_is_play_pub_ = create_publisher<std_msgs::msg::Bool>("/game/is_play", 10);
  game_hp_pub_ = create_publisher<std_msgs::msg::Float32>("/game/hp", 10);

  detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "aim_detector");

  reset_tracker_client_ = create_client<std_srvs::srv::Trigger>("/tracker/reset");

  nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10,
    std::bind(&UnifiedSerialNode::cmdVelCallback, this, std::placeholders::_1));

  ballistic_pitch_sub_ = create_subscription<std_msgs::msg::Float64>(
    "/ballistic/target_pitch", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ballistic_data_.target_pitch = msg->data;
    });

  ballistic_yaw_sub_ = create_subscription<std_msgs::msg::Float64>(
    "/ballistic/target_yaw", 10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ballistic_data_.target_yaw = msg->data;
    });

  ballistic_fire_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ballistic/fire", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ballistic_data_.fire_flag = msg->data;
    });

  ballistic_tracking_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ballistic/tracking", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ballistic_data_.tracking = msg->data;
    });

  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&UnifiedSerialNode::receiveData, this);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error creating serial port: %s - %s",
                 device_name_.c_str(), ex.what());
    throw ex;
  }

  last_nav_time_ = this->now();

  send_timer_ = create_wall_timer(
    std::chrono::milliseconds(1),
    std::bind(&UnifiedSerialNode::sendUnifiedData, this));
}

UnifiedSerialNode::~UnifiedSerialNode()
{
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void UnifiedSerialNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);

  nav_data_.linear_x = msg->linear.x;
  nav_data_.linear_y = msg->linear.y;
  nav_data_.linear_z = msg->linear.z;
  nav_data_.angular_x = msg->angular.x;
  nav_data_.angular_y = msg->angular.y;
  nav_data_.angular_z = msg->angular.z;
  nav_data_.has_data = true;
  nav_data_.last_update = this->now();
  last_nav_time_ = this->now();
  
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "Nav cmd_vel received: linear_x=%.3f, linear_y=%.3f, angular_z=%.3f",
      msg->linear.x, msg->linear.y, msg->angular.z);
}

void UnifiedSerialNode::sendUnifiedData()
{
  std::lock_guard<std::mutex> lock(data_mutex_);

  SendPacket packet;
  packet.header = 0xA5;
  packet.tracking = ballistic_data_.tracking ? 1 : 0;
  packet.target_pitch = ballistic_data_.target_pitch;
  packet.target_yaw = ballistic_data_.target_yaw;
  packet.fire_flag = ballistic_data_.fire_flag ? 1 : 0;
  packet.nav_linear_x = nav_data_.linear_x;
  packet.nav_linear_y = nav_data_.linear_y;
  packet.nav_angular_z = nav_data_.angular_z;

  std::vector<uint8_t> data = toVector(packet);
  crc16::Append_CRC16_Check_Sum(data.data(), sizeof(SendPacket));

  try {
    // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100,
    //     "SendPacket: tracking=%u, pitch=%.4f, yaw=%.4f, fire=%u, "
    //     "nav_x=%.3f, nav_y=%.3f, nav_z=%.3f",
    //     packet.tracking, packet.target_pitch, packet.target_yaw, packet.fire_flag,
    //     packet.nav_linear_x, packet.nav_linear_y, packet.nav_angular_z);

    // std::stringstream ss;
    // ss << "Raw bytes (" << data.size() << "): ";
    // for (size_t i = 0; i < data.size(); ++i) {
    //   ss << std::hex << std::setw(2) << std::setfill('0') << (int)data[i] << " ";
    // }
    // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100, "%s", ss.str().c_str());

    serial_driver_->port()->send(data);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error sending data: %s", ex.what());
  }
}

void UnifiedSerialNode::receiveData()
{
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(ReceivePacket));

  while (rclcpp::ok()) {
    try {

      serial_driver_->port()->receive(header);

      if (header[0] == 0x5A) {
        data.resize(sizeof(ReceivePacket) - 1);
        serial_driver_->port()->receive(data);
        data.insert(data.begin(), header[0]);

        ReceivePacket packet = fromVector(data);

        bool crc_ok = crc16::Verify_CRC16_Check_Sum(
          reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));

        if (crc_ok) {
          // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100,
          //     "ReceivePacket: detect_color=%u, task_mode=%u, reset=%u, is_play=%u, "
          //     "roll=%.4f, pitch=%.4f, yaw=%.4f, game_time=%u, ts=%u",
          //     packet.detect_color, packet.task_mode, packet.reset_tracker, packet.is_play,
          //     packet.roll, packet.pitch, packet.yaw, packet.game_time, packet.timestamp);

          // std::stringstream ss;
          // ss << "Raw bytes (" << data.size() << "): ";
          // for (size_t i = 0; i < data.size(); ++i) {
          //   ss << std::hex << std::setw(2) << std::setfill('0') << (int)data[i] << " ";
          // }
          // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100, "%s", ss.str().c_str());

          if (!initial_set_param_ || packet.detect_color != previous_receive_color_) {
            setParam(rclcpp::Parameter("detect_color", packet.detect_color));
            previous_receive_color_ = packet.detect_color;
          }

          if (packet.reset_tracker) {
            resetTracker();
          }
          //RCLCPP_INFO(get_logger(), "%d,%d",packet.HP,packet.is_play);
          std_msgs::msg::String task;
          std::string theory_task;
          if ((packet.game_time >= 329 && packet.game_time <= 359) ||
              (packet.game_time >= 239 && packet.game_time <= 269)) {
            theory_task = "small_buff";
          } else if ((packet.game_time >= 149 && packet.game_time <= 179) ||
                     (packet.game_time >= 74 && packet.game_time <= 104) ||
                     (packet.game_time > 0 && packet.game_time <= 29)) {
            theory_task = "large_buff";
          } else {
            theory_task = "aim";
          }

          if (packet.task_mode == 0) {
            task.data = theory_task;
          } else if (packet.task_mode == 1) {
            task.data = "aim";
          } else if (packet.task_mode == 2) {
            task.data = (theory_task == "aim") ? "auto" : theory_task;
          } else {
            task.data = "aim";
          }
          task_pub_->publish(task);
          
          std_msgs::msg::String record_controller;
          record_controller.data = packet.is_play ? "start" : "stop";
          record_controller_pub_->publish(record_controller);

          std_msgs::msg::Bool game_is_play;
          game_is_play.data = packet.is_play;
          game_is_play_pub_->publish(game_is_play);

          std_msgs::msg::Float32 game_hp;
          game_hp.data = packet.HP;
          game_hp_pub_->publish(game_hp);

          geometry_msgs::msg::TransformStamped t;
          t.header.stamp = this->now() - rclcpp::Duration::from_seconds(timestamp_offset_);
          t.header.frame_id = "base_footprint";
          t.child_frame_id = "gimbal_yaw";
          tf2::Quaternion q;
          if (use_lio_) {
            q.setRPY(0.0, packet.pitch, 0.0);
          } else {
            q.setRPY(0.0, packet.pitch, packet.yaw);
          }
          t.transform.rotation = tf2::toMsg(q);
          tf_broadcaster_->sendTransform(t);

          aim_msg::msg::TimeInfo aim_time_info;
          aim_time_info.header = t.header;
          aim_time_info.time = packet.timestamp;
          aim_time_info_pub_->publish(aim_time_info);

        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 20,
                           "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void UnifiedSerialNode::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "none");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "Invalid flow control value: " + fc_string};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "none");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{
        "Invalid parity value: " + pt_string};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "1");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{
        "Invalid stop_bits value: " + sb_string};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ = std::make_unique<drivers::serial_driver::SerialPortConfig>(
    baud_rate, fc, pt, sb);
}

void UnifiedSerialNode::reopenPort()
{
  RCLCPP_WARN(get_logger(), "Attempting to reopen serial port");
  try {
    if (serial_driver_->port()->is_open()) {
      serial_driver_->port()->close();
    }
    serial_driver_->port()->open();
    RCLCPP_INFO(get_logger(), "Serial port reopened successfully");
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Failed to reopen serial port: %s", ex.what());
  }
}

void UnifiedSerialNode::setParam(const rclcpp::Parameter & param)
{
  if (!detector_param_client_->service_is_ready()) {
    return;
  }

  auto future = detector_param_client_->set_parameters(
    {param}, [this, param](const auto & future) {
      if (future.get().at(0).successful) {
        initial_set_param_ = true;
        RCLCPP_INFO(this->get_logger(), "Successfully set detect_color to %ld", param.as_int());
      }
    });
}

void UnifiedSerialNode::resetTracker()
{
  if (!reset_tracker_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Reset tracker service is not ready");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_tracker_client_->async_send_request(request);
  RCLCPP_INFO(get_logger(), "Reset tracker");
}

}  // namespace rm_unified_serial

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_unified_serial::UnifiedSerialNode)
