#ifndef RM_AIM_DETECTOR_DETECTOR_NODE_H
#define RM_AIM_DETECTOR_DETECTOR_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <mutex>
#include <map>
#include "rm_aim_common/common.h"
#include "rm_aim_common/msg/armor.hpp"
#include "rm_aim_common/msg/armor_array.hpp"
#include "rm_aim_common/msg/shooter.hpp"

namespace rm_aim_detector {

using TargetCache = std::map<int, rm_aim_common::Point2d>;

class DetectorNode : public rclcpp::Node {
 public:
  DetectorNode();
  ~DetectorNode() override = default;

 private:
  void ImageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);

  void ParseShooter(const cv::Mat& img);
  void ParseArmorTargets(const cv::Mat& img);
  std::vector<std::pair<rm_aim_common::Point2d, cv::Rect>> DetectTargetsByColor(
      const cv::Mat& img, rm_aim_common::Color color, const cv::Rect& roi);
  void MatchTargetsAndCalcVel(std::vector<rm_aim_common::msg::Armor>& current_targets);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<rm_aim_common::msg::ArmorArray>::SharedPtr armors_pub_;
  rclcpp::Publisher<rm_aim_common::msg::Shooter>::SharedPtr shooter_pub_;

  rm_aim_common::msg::Shooter shooter_;
  TargetCache last_target_cache_;
  mutable std::mutex data_mutex_;
  int target_id_seq_ = 0;

  int kShooterAreaY_ = 500;
  int kArmorAreaY_ = 648;
  int kMinContourArea_ = 10;
  float kMinRectRatio_ = 0.1f;
  float kMaxRectRatio_ = 180.0f;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rcl_interfaces::msg::SetParametersResult OnParametersSet(
      const std::vector<rclcpp::Parameter>& parameters);

  int GenerateTargetId() { return target_id_seq_++; }
  void ResetTargetId() { target_id_seq_ = 0; }
};

} 

#endif // RM_AIM_DETECTOR_DETECTOR_NODE_H