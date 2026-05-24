// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include <cv_bridge/cv_bridge.h> // ROS图像与OpenCV图像转换
#include <rmw/qos_profiles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/convert.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/qos.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>
// 自定义头文件：装甲板数据结构、检测器基类、节点类
#include "aim_detector/aim.hpp"
#include "aim_detector/detector_node.hpp"

namespace rm_autoaim
{
aim_detector_node::aim_detector_node(const rclcpp::NodeOptions & options)
: Node("aim_detector", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting DetectorNode!");

  // Detector
  detector_ = initDetector();

  // 3. 创建装甲板结果发布器
  // 发布话题：/detector/aims，消息类型：aim_msg::msg::Aims（自定义接口）
  // QoS策略：rclcpp::SensorDataQoS()（适合传感器数据，低延迟、可靠性优先）
  aims_pub_ = this->create_publisher<aim_msg::msg::Aims>(
    "/detector/aims", rclcpp::SensorDataQoS());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  // 4. 初始化可视化Marker（用于RViz显示装甲板位置和分类结果）
  // 4.1 装甲板立方体Marker（表示装甲板三维位置）
  aim_marker_.ns = "aims";                // Marker命名空间（避免与其他Marker冲突）
  aim_marker_.action = visualization_msgs::msg::Marker::ADD;  // 动作：添加Marker
  aim_marker_.type = visualization_msgs::msg::Marker::CUBE;   // 类型：立方体
  aim_marker_.scale.x = 0.05;               // 立方体X轴尺寸（装甲板厚度，单位：米）
  aim_marker_.scale.z = 0.125;              // 立方体Z轴尺寸（装甲板高度）
  aim_marker_.color.a = 1.0;                // 透明度（1.0=完全不透明）
  aim_marker_.color.g = 0.5;                // 绿色分量
  aim_marker_.color.b = 1.0;                // 蓝色分量（最终颜色：青蓝色）
  aim_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);  // 存活时间（0.1秒未更新则消失）

  // 4.2 分类结果文本Marker（显示装甲板编号，如"1"、"2"）
  text_marker_.ns = "classification";         // 命名空间：分类结果
  text_marker_.action = visualization_msgs::msg::Marker::ADD;  // 动作：添加
  text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;  // 类型：面向相机的文本
  text_marker_.scale.z = 0.1;                 // 文本大小（Z轴缩放，单位：米）
  text_marker_.color.a = 1.0;                 // 透明度
  text_marker_.color.r = 1.0;                 // 红色分量
  text_marker_.color.g = 1.0;                 // 绿色分量
  text_marker_.color.b = 1.0;                 // 蓝色分量（最终颜色：白色）
  text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);  // 存活时间

  // 4.3 创建MarkerArray发布器（发布多个Marker，话题：/detector/marker，队列大小10）
  marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);
RCLCPP_INFO(this->get_logger(), "debug :1");
  // 5. 初始化调试模式（通过参数"debug"控制，默认关闭）
  // 【保留这处声明！】声明并获取debug参数，避免重复
  debug_ = this->declare_parameter("debug", true);  
  if (debug_) {
    createDebugPublishers();  // 若开启调试，创建调试用发布器
  }

  // 6. 订阅任务模式话题（/task_mode）：控制是否进入瞄准任务
  is_aim_task_ = true;  // 初始默认：开启瞄准任务
  task_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/task_mode", 10,  // 话题名、队列大小10
    // 回调函数绑定：收到任务消息时调用taskCallback
    std::bind(&aim_detector_node::taskCallback, this, std::placeholders::_1));
  // 7. 监控"debug"参数变化（支持动态开启/关闭调试模式）
  // 【删除第二处重复声明的代码！】删除以下两行
  // this->declare_parameter("debug", false);
  // debug_ = this->get_parameter("debug").as_bool();
  
  // 【保留Foxy兼容的参数回调逻辑】
  // 2. 根据初始debug值创建/销毁调试发布器（此处可省略，因第5步已初始化）
  // debug_ ? createDebugPublishers() : destroyDebugPublishers();
  
  // 3. 设置Foxy兼容的参数回调（替代ParameterEventHandler）
  param_callback_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& parameters) -> rcl_interfaces::msg::SetParametersResult {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          bool debug_updated = false;
          
          // 遍历所有参数变更
          for (const auto& param : parameters) {
              if (param.get_name() == "debug") {
                  // 检查参数类型是否为布尔值
                  if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                      result.successful = false;
                      result.reason = "Parameter 'debug' must be a boolean";
                      return result;
                  }
                  
                  // 更新debug_变量并标记已更新
                  debug_ = param.as_bool();
                  debug_updated = true;
              }
          }
          
          // 4. 若debug参数更新，动态管理调试发布器
          if (debug_updated) {
              debug_ ? createDebugPublishers() : destroyDebugPublishers();
          }
          
          return result;
      }
  );


  // 8. 订阅相机内参话题（/camera_info）：获取相机校准参数（焦距、畸变系数等）
  cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera_info", rclcpp::SensorDataQoS(),  // 话题名、QoS策略（传感器数据）
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info) {
      // 提取相机光心（k[2] = cx，k[5] = cy，对应OpenCV内参矩阵的(cx, cy)）
      cam_center_ = cv::Point2f(camera_info->k[2], camera_info->k[5]);
      // 保存相机内参（智能指针，避免拷贝）
      cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
      // 初始化PnP解算器（输入内参k和畸变系数d，用于后续装甲板位姿解算）
      pnp_solver_ = std::make_unique<PnPSolver>(camera_info->k, camera_info->d);
      // 只需要订阅一次内参（相机启动后内参固定），订阅后立即销毁订阅器
      cam_info_sub_.reset();
    });
  // 9. 订阅图像话题（/image_raw）：核心数据输入，触发装甲板检测
  img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/image_raw", rclcpp::SensorDataQoS(),  // 话题名、QoS策略（低延迟）
    // 回调函数绑定：收到图像时调用imageCallback
    std::bind(&aim_detector_node::imageCallback, this, std::placeholders::_1));

}


void aim_detector_node::taskCallback(const std_msgs::msg::String::SharedPtr task_msg)
{
  std::string task_mode = task_msg->data;
  if (task_mode == "aim") {
    is_aim_task_ = true;
  } else {
    is_aim_task_ = false;
  }
}

//核心函数,每次摄像头获取到的数据,都会在这里处理
void aim_detector_node::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
  auto aims = detectAims(img_msg);

  if (pnp_solver_ != nullptr && is_aim_task_) {
    aims_msg_.header = aim_marker_.header = text_marker_.header = img_msg->header;
    aims_msg_.aims.clear();
    marker_array_.markers.clear();
    aim_marker_.id = 0;
    text_marker_.id = 0;
    aim_msg::msg::Aim aim_msg;
    for (const auto & aim : aims) {
      if (aim.left_light.top.x == 0 && aim.left_light.top.y == 0) {
        RCLCPP_WARN(this->get_logger(), "Left light top point is invalid!");
        continue;
      }
      if (aim.right_light.bottom.x == 0 && aim.right_light.bottom.y == 0) {
        RCLCPP_WARN(this->get_logger(), "Right light bottom point is invalid!");
        continue;
      }
      cv::Mat rvec, tvec;
      bool success = pnp_solver_->solvePnP(aim, rvec, tvec);

      if (success) {
         
        // Fill basic info
        aim_msg.type = AIM_TYPE_STR[static_cast<int>(aim.type)];
        aim_msg.number = aim.number;

        // Fill pose
        aim_msg.pose.position.x = tvec.at<double>(0);
        aim_msg.pose.position.y = tvec.at<double>(1);
        aim_msg.pose.position.z = tvec.at<double>(2);
        // rvec to 3x3 rotation matrix
        cv::Mat rotation_matrix;
        cv::Rodrigues(rvec, rotation_matrix);
        // rotation matrix to quaternion
        tf2::Matrix3x3 tf2_rotation_matrix(
          rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
          rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
          rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
          rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
          rotation_matrix.at<double>(2, 2));
        tf2::Quaternion tf2_q;
        tf2_rotation_matrix.getRotation(tf2_q);
        aim_msg.pose.orientation = tf2::toMsg(tf2_q);

        // Fill the distance to image center
        aim_msg.distance_to_image_center = pnp_solver_->calculateDistanceToCenter(aim.center);

        // Fill keypoints
        aim_msg.kpts.clear();
        for (const auto & pt :
             {aim.left_light.top, aim.left_light.bottom, aim.right_light.bottom,
              aim.right_light.top}) {
          geometry_msgs::msg::Point point;
          point.x = pt.x;
          point.y = pt.y;
          aim_msg.kpts.emplace_back(point);
        }

        // Fill the markers
        aim_marker_.id++;
        aim_marker_.scale.y = aim.type == AimType::SMALL ? 0.135 : 0.23;
        aim_marker_.pose = aim_msg.pose;
        text_marker_.id++;
        text_marker_.pose.position = aim_msg.pose.position;
        text_marker_.pose.position.y -= 0.1;
        text_marker_.text = aim.classfication_result;
        aims_msg_.aims.emplace_back(aim_msg);
        marker_array_.markers.emplace_back(aim_marker_);
        marker_array_.markers.emplace_back(text_marker_);
      } else {
        RCLCPP_WARN(this->get_logger(), "PnP failed!");
      }
    }

    // Publishing detected aims
    aims_pub_->publish(aims_msg_);

    // Publishing marker
    //publishMarkers();
  }
}

std::unique_ptr<Detector> aim_detector_node::initDetector()
{
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.integer_range.resize(1);
  param_desc.integer_range[0].step = 1;
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 255;
  int binary_thres = declare_parameter("binary_thres", 160, param_desc);

  param_desc.description = "0-RED, 1-BLUE";
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 1;
  auto detect_color = declare_parameter("detect_color", RED, param_desc);

  Detector::LightParams l_params = {
    .min_ratio = declare_parameter("light.min_ratio", 0.1),
    .max_ratio = declare_parameter("light.max_ratio", 0.5),
    .max_angle = declare_parameter("light.max_angle", 50.0),
    .min_fill_ratio = declare_parameter("light.min_fill_ratio", 0.8),
  };

  Detector::AimParams a_params = {
    .min_light_ratio = declare_parameter("aim.min_light_ratio", 0.6),
    .min_small_center_distance = declare_parameter("aim.min_small_center_distance", 0.8),
    .max_small_center_distance = declare_parameter("aim.max_small_center_distance", 3.2),
    .min_large_center_distance = declare_parameter("aim.min_large_center_distance", 3.2),
    .max_large_center_distance = declare_parameter("aim.max_large_center_distance", 5.5),
    .max_angle = declare_parameter("aim.max_angle", 45.0)};

  auto detector = std::make_unique<Detector>(binary_thres, detect_color, l_params, a_params);

  // Init classifier
  auto pkg_path = ament_index_cpp::get_package_share_directory("aim_detector");
  auto model_path = pkg_path + "/model/mlp.onnx";
  auto label_path = pkg_path + "/model/label.txt";
  double threshold = this->declare_parameter("classifier_threshold", 0.7);
  std::vector<std::string> ignore_classes =
    this->declare_parameter("ignore_classes", std::vector<std::string>{"negative"});
  detector->classifier =
    std::make_unique<NumberClassifier>(model_path, label_path, threshold, ignore_classes);

  return detector;
}

std::vector<Aim> aim_detector_node::detectAims(
  const sensor_msgs::msg::Image::ConstSharedPtr & img_msg)
{
if (!img_msg) {
    RCLCPP_FATAL(this->get_logger(), "img_msg is nullptr! 图像消息为空");
    return {};
  }
  if (img_msg->width <= 0 || img_msg->height <= 0) {
    RCLCPP_ERROR(this->get_logger(), "Invalid image size: %dx%d 图像尺寸非法", img_msg->width, img_msg->height);
    return {};
  }

  
  
  // Convert ROS img to cv::Mat
  auto img = cv_bridge::toCvShare(img_msg, "rgb8")->image;//装换成可以opencv处理的图像格式

  // detector_是Detector的实例,其中他的子成员还有classifiter的实例
  detector_->binary_thres = get_parameter("binary_thres").as_int();


  detector_->detect_color = get_parameter("detect_color").as_int();

  detector_->classifier->threshold = get_parameter("classifier_threshold").as_double();

  auto aims = detector_->detect(img);

  auto final_time = this->now();
  auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;//这是从最后获取的最近的一帧的时间到进入该函数的时间,如果时延高那么这个值可能会很高
  RCLCPP_DEBUG_STREAM(this->get_logger(), "Latency: " << latency << "ms");
  // Publish debug info
  if (debug_) {//调试数据,把他输出到图像上并打印
    binary_img_pub_.publish(
      cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());

    // Sort lights and aims data by x coordinate
    std::sort(
      detector_->debug_lights.data.begin(), detector_->debug_lights.data.end(),
      [](const auto & l1, const auto & l2) { return l1.center_x < l2.center_x; });
    std::sort(
      detector_->debug_aims.data.begin(), detector_->debug_aims.data.end(),
      [](const auto & a1, const auto & a2) { return a1.center_x < a2.center_x; });

    lights_data_pub_->publish(detector_->debug_lights);
    aims_data_pub_->publish(detector_->debug_aims);

    if (!aims.empty()) {
      auto all_num_img = detector_->getAllNumbersImage();
      number_img_pub_.publish(
        *cv_bridge::CvImage(img_msg->header, "mono8", all_num_img).toImageMsg());
    }
    detector_->drawResults(img);
    // Draw camera center
    cv::circle(img, cam_center_, 5, cv::Scalar(255, 0, 0), 2);
    // Draw latency
    std::stringstream latency_ss;
    latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
    auto latency_s = latency_ss.str();
    cv::putText(
      img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
    result_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", img).toImageMsg());
  }
  return aims;//返回Aim结构体数据
}

void aim_detector_node::createDebugPublishers()
{
  lights_data_pub_ =
    this->create_publisher<aim_msg::msg::DebugLights>("/detector/debug_lights", 10);
  aims_data_pub_ =
    this->create_publisher<aim_msg::msg::DebugAims>("/detector/debug_aims", 10);

  binary_img_pub_ = image_transport::create_publisher(this, "/detector/binary_img");
  number_img_pub_ = image_transport::create_publisher(this, "/detector/number_img");
  result_img_pub_ = image_transport::create_publisher(this, "/detector/result_img");
}

void aim_detector_node::destroyDebugPublishers()
{
  lights_data_pub_.reset();
  aims_data_pub_.reset();

  binary_img_pub_.shutdown();
  number_img_pub_.shutdown();
  result_img_pub_.shutdown();
}

void aim_detector_node::publishMarkers()
{
  using Marker = visualization_msgs::msg::Marker;
  aim_marker_.action = aims_msg_.aims.empty() ? Marker::DELETE : Marker::ADD;
  marker_array_.markers.emplace_back(aim_marker_);
  marker_pub_->publish(marker_array_);
}

}  // namespace rm_autoaim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_autoaim::aim_detector_node)
