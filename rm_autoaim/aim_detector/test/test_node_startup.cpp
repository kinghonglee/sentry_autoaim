// Copyright 2022 Chen Jun

#include <gtest/gtest.h>

#include <rclcpp/executors.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/utilities.hpp>

// STD
#include <memory>

#include "aim_detector/detector_node.hpp"

TEST(ArmorDetectorNodeTest, NodeStartupTest)//测试文件,测试detector_node结点是否正常的创建销毁
{
  rclcpp::NodeOptions options;
  auto node = std::make_shared<rm_autoaim::aim_detector_node>(options);
  node.reset();
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
