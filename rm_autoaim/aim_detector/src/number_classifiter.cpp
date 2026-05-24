// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>

// STL
#include <algorithm>
#include <cstddef>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "aim_detector/aim.hpp"
#include "aim_detector/number_classifier.hpp"

namespace rm_autoaim
{
NumberClassifier::NumberClassifier(
  const std::string & model_path, const std::string & label_path, const double thre,
  const std::vector<std::string> & ignore_classes)
: threshold(thre), ignore_classes_(ignore_classes)
{
  net_ = cv::dnn::readNetFromONNX(model_path);

  std::ifstream label_file(label_path);
  std::string line;
  while (std::getline(label_file, line)) {
    class_names_.push_back(line);
  }
}

void NumberClassifier::extractNumbers(const cv::Mat & src, std::vector<Aim> & aims)
{
  // Light length in image
  const int light_length = 12;
  // Image size after warp
  const int warp_height = 28;
  const int small_aim_width = 32;
  const int large_aim_width = 54;
  // Number ROI size
  const cv::Size roi_size(20, 28);

  for (auto & aim : aims) {
    // Warp perspective transform
    cv::Point2f lights_vertices[4] = {
      aim.left_light.bottom, aim.left_light.top, aim.right_light.top,
      aim.right_light.bottom};

    const int top_light_y = (warp_height - light_length) / 2 - 1;
    const int bottom_light_y = top_light_y + light_length;
    const int warp_width = aim.type == AimType::SMALL ? small_aim_width : large_aim_width;
    cv::Point2f target_vertices[4] = {
      cv::Point(0, bottom_light_y),
      cv::Point(0, top_light_y),
      cv::Point(warp_width - 1, top_light_y),
      cv::Point(warp_width - 1, bottom_light_y),
    };
    cv::Mat number_image;
    auto rotation_matrix = cv::getPerspectiveTransform(lights_vertices, target_vertices);
    cv::warpPerspective(src, number_image, rotation_matrix, cv::Size(warp_width, warp_height));

    // Get ROI
    number_image =
      number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));

    // Binarize
    cv::cvtColor(number_image, number_image, cv::COLOR_RGB2GRAY);
    cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

    aim.number_img = number_image;
  }
}

void NumberClassifier::classify(std::vector<Aim> & aims)
{
  for (auto & aim : aims) {
    cv::Mat image = aim.number_img.clone();

    // Normalize
    image = image / 255.0;

    // Create blob from image
    cv::Mat blob;
    cv::dnn::blobFromImage(image, blob);

    // Set the input blob for the neural network
    net_.setInput(blob);
    // Forward pass the image blob through the model
    cv::Mat outputs = net_.forward();

    // Do softmax
    float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
    cv::Mat softmax_prob;
    cv::exp(outputs - max_prob, softmax_prob);
    float sum = static_cast<float>(cv::sum(softmax_prob)[0]);
    softmax_prob /= sum;

    double confidence;
    cv::Point class_id_point;
    minMaxLoc(softmax_prob.reshape(1, 1), nullptr, &confidence, nullptr, &class_id_point);
    int label_id = class_id_point.x;

    aim.confidence = confidence;
    aim.number = class_names_[label_id];

    std::stringstream result_ss;
    result_ss << aim.number << ": " << std::fixed << std::setprecision(1)
              << aim.confidence * 100.0 << "%";
    aim.classfication_result = result_ss.str();
  }

  aims.erase(
    std::remove_if(
      aims.begin(), aims.end(),
      [this](const Aim & aim) {
        if (aim.confidence < threshold) {
          return true;
        }

        for (const auto & ignore_class : ignore_classes_) {
          if (aim.number == ignore_class) {
            return true;
          }
        }

        bool mismatch_aim_type = false;
        if (aim.type == AimType::LARGE) {
          mismatch_aim_type =
            aim.number == "outpost" || aim.number == "2" || aim.number == "guard";
        } else if (aim.type == AimType::SMALL) {
          mismatch_aim_type = aim.number == "1" || aim.number == "base";
        }
        return mismatch_aim_type;
      }),
    aims.end());
}

}  // namespace rm_autoaim
