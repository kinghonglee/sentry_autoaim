// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>

// STD
#include <algorithm>
#include <cmath>
#include <vector>

#include "aim_detector/detector.hpp"
#include "aim_msg/msg/debug_aim.hpp"
#include "aim_msg/msg/debug_light.hpp"

#include <iostream>
#include <string>
namespace rm_autoaim
{//将外界这几个值赋给类的成员变量
Detector::Detector(
  const int & bin_thres, const int & color, const LightParams & l, const AimParams & a)
: binary_thres(bin_thres), detect_color(color), l(l), a(a)
{
}

std::vector<Aim> Detector::detect(const cv::Mat & input)
{

  binary_img = preprocessImage(input);

  lights_ = findLights(input, binary_img);
  
  aims_ = matchLights(lights_);
  if (!aims_.empty()) {
    classifier->extractNumbers(input, aims_);
    classifier->classify(aims_);
  }
  return aims_;
}

cv::Mat Detector::preprocessImage(const cv::Mat & rgb_img)//将原始彩色图像转换为二值化图像
{
  cv::Mat gray_img;
  cv::cvtColor(rgb_img, gray_img, cv::COLOR_RGB2GRAY);

  cv::Mat binary_img;
  cv::threshold(gray_img, binary_img, binary_thres, 255, cv::THRESH_BINARY);

  return binary_img;
}

std::vector<Light> Detector::findLights(const cv::Mat & rgb_img, const cv::Mat & binary_img)
{
  // 使用std::vector简化后续代码书写
  using std::vector;
  
  // 定义存储轮廓的向量，每个轮廓是点的集合
  vector<vector<cv::Point>> contours;
  // 定义存储轮廓层级关系的向量（用于描述轮廓之间的嵌套关系）
  vector<cv::Vec4i> hierarchy;
  
  // 从二值图像中查找轮廓
  // RETR_EXTERNAL：只检测最外层轮廓
  // CHAIN_APPROX_SIMPLE：压缩水平、垂直和对角线方向的线段，只保留端点
  cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  // 存储检测到的光源对象
  vector<Light> lights;
  // 清空调试用的光源数据（可能用于可视化）
  this->debug_lights.data.clear();

  // 遍历每个找到的轮廓
  for (const auto & contour : contours) {
    // 过滤掉点数太少的轮廓（少于5个点无法形成有效的多边形）
    if (contour.size() < 5) continue;

    // 计算轮廓的边界矩形（轴对齐的矩形）
    auto b_rect = cv::boundingRect(contour);
    // 计算轮廓的最小外接矩形（可以是旋转的矩形）
    auto r_rect = cv::minAreaRect(contour);
    
    // 创建一个与边界矩形大小相同的掩码图像（单通道，8位，初始化为0）
    cv::Mat mask = cv::Mat::zeros(b_rect.size(), CV_8UC1);

    // 存储相对于边界矩形的轮廓点
    std::vector<cv::Point> mask_contour;
    
    // 将轮廓点从原图坐标转换为边界矩形内的相对坐标
    // （减去边界矩形左上角的x和y坐标）
    for (const auto & p : contour) {
      mask_contour.emplace_back(p - cv::Point(b_rect.x, b_rect.y));
    }

    // 调试输出：标记开始填充多边形
    //std::cout<<mask_contour<<std::endl;

std::vector<std::vector<cv::Point>> contours_to_fill;
contours_to_fill.push_back(mask_contour);  // 显式添加轮廓
cv::fillPoly(mask, contours_to_fill, 255);  // 使用显式容器
    // 在掩码图像上填充多边形
    // 使用转换后的相对坐标轮廓，填充颜色为255（白色）

    //std::cout<<"findLights:1"<<std::endl;
    std::vector<cv::Point> points;
    cv::findNonZero(mask, points);
    // points / rotated rect area
    bool is_fill_rotated_rect =
      points.size() / (r_rect.size.width * r_rect.size.height) > l.min_fill_ratio;
    cv::Vec4f return_param;
    cv::fitLine(points, return_param, cv::DIST_L2, 0, 0.01, 0.01);
    cv::Point2f top, bottom;
    double angle_k;
    if (int(return_param[0] * 100) == 100 || int(return_param[1] * 100) == 0) {
      top = cv::Point2f(b_rect.x + b_rect.width / 2, b_rect.y);
      bottom = cv::Point2f(b_rect.x + b_rect.width / 2, b_rect.y + b_rect.height);
      angle_k = 0;
    } else {
      auto k = return_param[1] / return_param[0];
      auto b = (return_param[3] + b_rect.y) - k * (return_param[2] + b_rect.x);
      top = cv::Point2f((b_rect.y - b) / k, b_rect.y);
      bottom = cv::Point2f((b_rect.y + b_rect.height - b) / k, b_rect.y + b_rect.height);
      angle_k = std::atan(k) / CV_PI * 180 - 90;
      if (angle_k > 90) {
        angle_k = 180 - angle_k;
      }
    }
    auto light = Light(b_rect, top, bottom, points.size(), angle_k);

    if (isLight(light) && is_fill_rotated_rect) {
      auto rect = light;
      if (  // Avoid assertion failed
        0 <= rect.x && 0 <= rect.width && rect.x + rect.width <= rgb_img.cols && 0 <= rect.y &&
        0 <= rect.height && rect.y + rect.height <= rgb_img.rows) {
        int sum_r = 0, sum_b = 0;
        auto roi = rgb_img(rect);
        // Iterate through the ROI
        for (int i = 0; i < roi.rows; i++) {
          for (int j = 0; j < roi.cols; j++) {
            if (cv::pointPolygonTest(contour, cv::Point2f(j + rect.x, i + rect.y), false) >= 0) {
              // if point is inside contour
              sum_r += roi.at<cv::Vec3b>(i, j)[0];
              sum_b += roi.at<cv::Vec3b>(i, j)[2];
            }
          }
        }
        // Sum of red pixels > sum of blue pixels ?
        light.color = sum_r > sum_b ? RED : BLUE;
        lights.emplace_back(light);
      }
    }
  }

  return lights;
}

bool Detector::isLight(const Light & light)
{
  // The ratio of light (short side / long side)
  float ratio = light.width / light.length;
  bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;

  bool angle_ok = light.tilt_angle < l.max_angle;

  bool is_light = ratio_ok && angle_ok;

  // Fill in debug information
  aim_msg::msg::DebugLight light_data;
  light_data.center_x = light.center.x;
  light_data.ratio = ratio;
  light_data.angle = light.tilt_angle;
  light_data.is_light = is_light;
  this->debug_lights.data.emplace_back(light_data);

  return is_light;
}

std::vector<Aim> Detector::matchLights(const std::vector<Light> & lights)
{
  std::vector<Aim> aims;
  this->debug_aims.data.clear();

  // Loop all the pairing of lights
  for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
    for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
      if (light_1->color != detect_color || light_2->color != detect_color) continue;

      if (containLight(*light_1, *light_2, lights)) {
        continue;
      }

      auto type = isAim(*light_1, *light_2);
      if (type != AimType::INVALID) {
        auto aim = Aim(*light_1, *light_2);
        aim.type = type;
        aims.emplace_back(aim);
      }
    }
  }

  return aims;
}

// Check if there is another light in the boundingRect formed by the 2 lights
bool Detector::containLight(
  const Light & light_1, const Light & light_2, const std::vector<Light> & lights)
{
  auto points = std::vector<cv::Point2f>{light_1.top, light_1.bottom, light_2.top, light_2.bottom};
  auto bounding_rect = cv::boundingRect(points);

  for (const auto & test_light : lights) {
    if (test_light.center == light_1.center || test_light.center == light_2.center) continue;

    if (
      bounding_rect.contains(test_light.top) || bounding_rect.contains(test_light.bottom) ||
      bounding_rect.contains(test_light.center)) {
      return true;
    }
  }

  return false;
}

AimType Detector::isAim(const Light & light_1, const Light & light_2)
{
  // Ratio of the length of 2 lights (short side / long side)
  float light_length_ratio = light_1.length < light_2.length ? light_1.length / light_2.length
                                                             : light_2.length / light_1.length;
  bool light_ratio_ok = light_length_ratio > a.min_light_ratio;

  // Distance between the center of 2 lights (unit : light length)
  float avg_light_length = (light_1.length + light_2.length) / 2;
  float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
  bool center_distance_ok = (a.min_small_center_distance <= center_distance &&
                             center_distance < a.max_small_center_distance) ||
                            (a.min_large_center_distance <= center_distance &&
                             center_distance < a.max_large_center_distance);

  // Angle of light center connection
  cv::Point2f diff = light_1.center - light_2.center;
  float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
  bool angle_ok = angle < a.max_angle;

  bool is_aim = light_ratio_ok && center_distance_ok && angle_ok;

  // Judge aim type
  AimType type;
  if (is_aim) {
    type = center_distance > a.min_large_center_distance ? AimType::LARGE : AimType::SMALL;
  } else {
    type = AimType::INVALID;
  }

  // Fill in debug information
  aim_msg::msg::DebugAim aim_data;
  aim_data.type = AIM_TYPE_STR[static_cast<int>(type)];
  aim_data.center_x = (light_1.center.x + light_2.center.x) / 2;
  aim_data.light_ratio = light_length_ratio;
  aim_data.center_distance = center_distance;
  aim_data.angle = angle;
  this->debug_aims.data.emplace_back(aim_data);

  return type;
}

cv::Mat Detector::getAllNumbersImage()
{
  if (aims_.empty()) {
    return cv::Mat(cv::Size(20, 28), CV_8UC1);
  } else {
    std::vector<cv::Mat> number_imgs;
    number_imgs.reserve(aims_.size());
    for (auto & aim : aims_) {
      number_imgs.emplace_back(aim.number_img);
    }
    cv::Mat all_num_img;
    cv::vconcat(number_imgs, all_num_img);
    return all_num_img;
  }
}

void Detector::drawResults(cv::Mat & img)
{
  // Draw Lights
  for (const auto & light : lights_) {
    cv::circle(img, light.top, 3, cv::Scalar(255, 255, 255), 1);
    cv::circle(img, light.bottom, 3, cv::Scalar(255, 255, 255), 1);
    auto line_color = light.color == RED ? cv::Scalar(255, 255, 0) : cv::Scalar(255, 0, 255);
    cv::line(img, light.top, light.bottom, line_color, 1);
  }

  // Draw aims
  for (const auto & aim : aims_) {
    cv::line(img, aim.left_light.top, aim.right_light.bottom, cv::Scalar(0, 255, 0), 2);
    cv::line(img, aim.left_light.bottom, aim.right_light.top, cv::Scalar(0, 255, 0), 2);
  }

  // Show numbers and confidence
  for (const auto & aim : aims_) {
    cv::putText(
      img, aim.classfication_result, aim.left_light.top, cv::FONT_HERSHEY_SIMPLEX, 0.8,
      cv::Scalar(0, 255, 255), 2);
  }
}

}  // namespace rm_autoaim
