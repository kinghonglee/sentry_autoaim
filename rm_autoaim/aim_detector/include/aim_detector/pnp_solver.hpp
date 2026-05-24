// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#ifndef AIM_DETECTOR__PNP_SOLVER_HPP_
#define AIM_DETECTOR__PNP_SOLVER_HPP_

#include <geometry_msgs/msg/point.hpp>
#include <opencv2/core.hpp>

// STD
#include <array>
#include <vector>

#include "aim_detector/aim.hpp"

namespace rm_autoaim
{
class PnPSolver
{
public:
  PnPSolver(
    const std::array<double, 9> & camera_matrix,
    const std::vector<double> & distortion_coefficients);

  // Get 3d position
  bool solvePnP(const Aim & aim, cv::Mat & rvec, cv::Mat & tvec);

  // Calculate the distance between aim center and image center
  float calculateDistanceToCenter(const cv::Point2f & image_point);

private:
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;

  // Unit: mm
  static constexpr float SMALL_AIM_WIDTH = 138;
  static constexpr float SMALL_AIM_HEIGHT = 125;
  static constexpr float LARGE_AIM_WIDTH = 235;
  static constexpr float LARGE_AIM_HEIGHT = 125;

  // Four vertices of aim in 3d
  std::vector<cv::Point3f> small_aim_points_;
  std::vector<cv::Point3f> large_aim_points_;
};

}  // namespace rm_autoaim

#endif  
