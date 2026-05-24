// Copyright 2022 Chen Jun

#include <gtest/gtest.h> // 引入 Google Test 框架，用于编写和运行测试

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <opencv2/core/mat.hpp>

// STL
#include <algorithm>
#include <chrono>
#include <iostream>
#include <map>
#include <vector>

#include "aim_detector/number_classifier.hpp" // 引入被测试的数字分类器类

using hrc = std::chrono::high_resolution_clock;// 简化高精度时钟类型名

TEST(test_nc, benchmark)
{
  auto pkg_path = ament_index_cpp::get_package_share_directory("aim_detector");
  auto model_path = pkg_path + "/model/mlp.onnx";
  auto label_path = pkg_path + "/model/label.txt";
  rm_autoaim::NumberClassifier nc(model_path, label_path, 0.5);//加载模型

  auto dummy_aims = std::vector<rm_autoaim::Aim>(1);
  auto test_mat = cv::Mat(20, 28, CV_8UC1);
  dummy_aims[0].number_img = test_mat;

  int loop_num = 200;
  int warm_up = 30;

  double time_min = DBL_MAX;
  double time_max = -DBL_MAX;
  double time_avg = 0;

  for (int i = 0; i < warm_up + loop_num; i++) {
    auto start = hrc::now();
    nc.classify(dummy_aims);
    auto end = hrc::now();
    double time = std::chrono::duration<double, std::milli>(end - start).count();
    if (i >= warm_up) {
      time_min = std::min(time_min, time);
      time_max = std::max(time_max, time);
      time_avg += time;
    }
  }
  time_avg /= loop_num;

  std::cout << "time_min: " << time_min << "ms" << std::endl;
  std::cout << "time_max: " << time_max << "ms" << std::endl;
  std::cout << "time_avg: " << time_avg << "ms" << std::endl;
}
