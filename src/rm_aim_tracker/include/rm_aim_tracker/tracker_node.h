#ifndef RM_AIM_TRACKER_TRACKER_NODE_H
#define RM_AIM_TRACKER_TRACKER_NODE_H

#include <rclcpp/rclcpp.hpp>
#include "rm_aim_common/msg/armor.hpp"
#include "rm_aim_common/msg/armor_array.hpp"
#include "rm_aim_common/msg/shooter.hpp"
#include "rm_aim_tracker/kalman_filter.h"

namespace rm_aim_tracker {

class TrackerNode : public rclcpp::Node {
 public:
  TrackerNode();
  ~TrackerNode() override = default;

 private:
  // ROS2 回调
  void ArmorsCallback(const rm_aim_common::msg::ArmorArray::ConstSharedPtr msg);
  void ShooterCallback(const rm_aim_common::msg::Shooter::ConstSharedPtr msg);

  // 跟踪逻辑
  void LockOptimalTarget(const std::vector<rm_aim_common::msg::Armor>& armors);
  rm_aim_common::Point2d PredictFuturePosition();

  // 发布者和订阅者
  rclcpp::Subscription<rm_aim_common::msg::ArmorArray>::SharedPtr armors_sub_;
  rclcpp::Subscription<rm_aim_common::msg::Shooter>::SharedPtr shooter_sub_;
  rclcpp::Publisher<rm_aim_common::msg::Armor>::SharedPtr future_target_pub_;

  // 数据
  KalmanFilter kalman_filter_;
  rm_aim_common::msg::Shooter shooter_;
  rm_aim_common::msg::Armor current_target_;
  bool has_valid_target_ = false;

  // 参数（可热更新）
  float kalman_q_pos_ = 0.1f;
  float kalman_q_vel_ = 1.5f;
  float kalman_r_ = 0.1f;
  int predict_iterations_ = 3;
  float bullet_speed_ = 600.0f;
  float boost_far_ = 0.9f;
  float boost_mid_ = 1.0f;
  float boost_near_ = 1.0f;

  // 参数回调
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rcl_interfaces::msg::SetParametersResult OnParametersSet(
      const std::vector<rclcpp::Parameter>& parameters);
};

} // namespace rm_aim_tracker

#endif // RM_AIM_TRACKER_TRACKER_NODE_H
