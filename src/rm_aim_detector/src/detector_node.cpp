#include "rm_aim_detector/detector_node.h"

namespace rm_aim_detector {

DetectorNode::DetectorNode() : Node("armor_detector") {
  // 声明参数
  this->declare_parameter("detector.shooter_area_y", 500);
  this->declare_parameter("detector.armor_area_y", 648);
  this->declare_parameter("detector.min_contour_area", 10);
  this->declare_parameter("detector.min_rect_ratio", 0.1f);
  this->declare_parameter("detector.max_rect_ratio", 180.0f);

  // 注册参数热更新回调
  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&DetectorNode::OnParametersSet, this, std::placeholders::_1));

  // 初始化发布者和订阅者
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", qos, std::bind(&DetectorNode::ImageCallback, this, std::placeholders::_1));
  
  armors_pub_ = this->create_publisher<rm_aim_common::msg::ArmorArray>("/detector/armors", 10);
  shooter_pub_ = this->create_publisher<rm_aim_common::msg::Shooter>("/detector/shooter", 10);

  RCLCPP_INFO(this->get_logger(), "Armor detector node initialized");
}

rcl_interfaces::msg::SetParametersResult DetectorNode::OnParametersSet(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto& param : parameters) {
    if (param.get_name() == "detector.shooter_area_y") {
      kShooterAreaY_ = param.as_int();
    } else if (param.get_name() == "detector.armor_area_y") {
      kArmorAreaY_ = param.as_int();
    } else if (param.get_name() == "detector.min_contour_area") {
      kMinContourArea_ = param.as_int();
    } else if (param.get_name() == "detector.min_rect_ratio") {
      kMinRectRatio_ = param.as_double();
    } else if (param.get_name() == "detector.max_rect_ratio") {
      kMaxRectRatio_ = param.as_double();
    }
  }
  return result;
}

void DetectorNode::ImageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  std::lock_guard<std::mutex> lock(data_mutex_);
  try {
    // ROS图像转OpenCV
    const auto cv_img_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
    const cv::Mat img = cv_img_ptr->image;

    // 先解析发射装置
    if (!shooter_.is_init) {
      ParseShooter(img);
      if (shooter_.is_init) {
        RCLCPP_INFO(this->get_logger(), "Shooter parsed! Color: %s",
                    shooter_.color == 0 ? "Red" : "Blue");
      } else {
        RCLCPP_WARN(this->get_logger(), "Shooter not found!");
      }
    }

    // 解析装甲板
    if (shooter_.is_init) {
      ParseArmorTargets(img);
    }

    // 发布发射装置信息
    shooter_.header = msg->header;
    shooter_pub_->publish(shooter_);

  } catch (const cv_bridge::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "CV Bridge error: %s", e.what());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Image parse error: %s", e.what());
  }
}

void DetectorNode::ParseShooter(const cv::Mat& img) {
  const cv::Rect shooter_roi(0, kShooterAreaY_, img.cols, img.rows - kShooterAreaY_);
  const cv::Mat roi_img = img(shooter_roi);

  const auto red_targets = DetectTargetsByColor(roi_img, rm_aim_common::Color::kRed, shooter_roi);
  const auto blue_targets = DetectTargetsByColor(roi_img, rm_aim_common::Color::kBlue, shooter_roi);

  RCLCPP_DEBUG(this->get_logger(), "Shooter detect: Red=%zu | Blue=%zu",
               red_targets.size(), blue_targets.size());

  if (!red_targets.empty()) {
    shooter_.x = red_targets[0].first.x;
    shooter_.y = red_targets[0].first.y;
    shooter_.color = 0; // Red
    shooter_.is_init = true;
  } else if (!blue_targets.empty()) {
    shooter_.x = blue_targets[0].first.x;
    shooter_.y = blue_targets[0].first.y;
    shooter_.color = 1; // Blue
    shooter_.is_init = true;
  } else {
    shooter_.is_init = false;
  }
}

void DetectorNode::ParseArmorTargets(const cv::Mat& img) {
  std::vector<rm_aim_common::msg::Armor> all_targets;
  ResetTargetId();

  const cv::Rect armor_roi(0, 0, img.cols, kArmorAreaY_);
  const cv::Mat roi_img = img(armor_roi);

  const rm_aim_common::Color enemy_color = 
      (shooter_.color == 0) ? rm_aim_common::Color::kBlue : rm_aim_common::Color::kRed;
  const rm_aim_common::Color ally_color = 
      (shooter_.color == 0) ? rm_aim_common::Color::kRed : rm_aim_common::Color::kBlue;

  const auto enemy_targets = DetectTargetsByColor(roi_img, enemy_color, armor_roi);
  const auto ally_targets = DetectTargetsByColor(roi_img, ally_color, armor_roi);

  RCLCPP_DEBUG(this->get_logger(), "Armor detect: Enemy=%zu | Ally=%zu",
               enemy_targets.size(), ally_targets.size());

  // 构造敌方目标
  for (const auto& target : enemy_targets) {
    rm_aim_common::msg::Armor armor;
    armor.id = GenerateTargetId();
    armor.x = target.first.x;
    armor.y = target.first.y;
    armor.color = (enemy_color == rm_aim_common::Color::kRed) ? 0 : 1;
    armor.state = 0; // Alive
    armor.is_enemy = true;
    armor.hit_count = 0;
    all_targets.push_back(armor);
  }

  // 构造己方目标
  for (const auto& target : ally_targets) {
    rm_aim_common::msg::Armor armor;
    armor.id = GenerateTargetId();
    armor.x = target.first.x;
    armor.y = target.first.y;
    armor.color = (ally_color == rm_aim_common::Color::kRed) ? 0 : 1;
    armor.state = 0; // Alive
    armor.is_enemy = false;
    armor.hit_count = 0;
    all_targets.push_back(armor);
  }

  // 匹配历史目标并计算速度
  MatchTargetsAndCalcVel(all_targets);

  // 更新历史缓存
  last_target_cache_.clear();
  for (const auto& target : all_targets) {
    last_target_cache_[target.id] = rm_aim_common::Point2d(target.x, target.y);
  }

  // 发布装甲板信息
  rm_aim_common::msg::ArmorArray armor_array;
  armor_array.header.stamp = this->now();
  armor_array.armors = all_targets;
  armors_pub_->publish(armor_array);
}

std::vector<std::pair<rm_aim_common::Point2d, cv::Rect>> DetectorNode::DetectTargetsByColor(
    const cv::Mat& img, rm_aim_common::Color color, const cv::Rect& roi) {
  std::vector<std::pair<rm_aim_common::Point2d, cv::Rect>> targets;
  cv::Mat hsv_img, mask;
  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

  // RGB→BGR→HSV
  cv::Mat bgr_img;
  cv::cvtColor(img, bgr_img, cv::COLOR_RGB2BGR);
  cv::cvtColor(bgr_img, hsv_img, cv::COLOR_BGR2HSV);

  // 生成颜色掩码
  if (color == rm_aim_common::Color::kRed) {
    mask = rm_aim_common::GetRedMask(hsv_img);
  } else {
    cv::Scalar low, high;
    rm_aim_common::GetColorThreshold(color, low, high);
    cv::inRange(hsv_img, low, high, mask);
  }

  // 形态学操作
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

  // 查找轮廓
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  // 按面积降序排序
  std::sort(contours.begin(), contours.end(),
            [](const std::vector<cv::Point>& c1, const std::vector<cv::Point>& c2) {
              return cv::contourArea(c1) > cv::contourArea(c2);
            });

  // 过滤有效轮廓
  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < kMinContourArea_) continue;

    const cv::Rect rect = cv::boundingRect(contour);
    const float ratio = static_cast<float>(rect.width) / rect.height;
    if (ratio < kMinRectRatio_ || ratio > kMaxRectRatio_) continue;

    // 计算中心并映射到原图坐标
    const cv::Point center(rect.x + rect.width/2 + roi.x, rect.y + rect.height/2 + roi.y);
    targets.emplace_back(rm_aim_common::Point2d(center), rect);
  }

  return targets;
}

void DetectorNode::MatchTargetsAndCalcVel(std::vector<rm_aim_common::msg::Armor>& current_targets) {
  if (last_target_cache_.empty()) return;

  for (auto& curr_target : current_targets) {
    float min_dist = 1e9f;
    int match_id = -1;

    // 匹配同颜色的历史目标
    for (const auto& [last_id, last_pos] : last_target_cache_) {
      const float dist = rm_aim_common::CalculateDistance(
          last_pos, rm_aim_common::Point2d(curr_target.x, curr_target.y));
      if (dist < min_dist) {
        min_dist = dist;
        match_id = last_id;
      }
    }

    // 计算速度（像素/秒）
    if (match_id != -1) {
      const auto& last_pos = last_target_cache_.at(match_id);
      curr_target.vel_x = (curr_target.x - last_pos.x) / rm_aim_common::kDt;
      curr_target.vel_y = (curr_target.y - last_pos.y) / rm_aim_common::kDt;
      // 限制速度范围
      curr_target.vel_x = std::clamp(curr_target.vel_x, -300.0f, 300.0f);
      curr_target.vel_y = std::clamp(curr_target.vel_y, -300.0f, 300.0f);
    } else {
      curr_target.vel_x = 0.0f;
      curr_target.vel_y = 0.0f;
    }
  }
}

} // namespace rm_aim_detector