#include "rm_aim_tracker/tracker_node.h"

namespace rm_aim_tracker {

TrackerNode::TrackerNode() : Node("armor_tracker") {
  // 声明参数
  this->declare_parameter("kalman.q_pos", 0.1f);
  this->declare_parameter("kalman.q_vel", 1.5f);
  this->declare_parameter("kalman.r", 0.1f);
  this->declare_parameter("predict.iterations", 3);
  this->declare_parameter("bullet.speed", 600.0f);
  this->declare_parameter("predict.boost.far", 0.9f);
  this->declare_parameter("predict.boost.mid", 1.0f);
  this->declare_parameter("predict.boost.near", 1.0f);

  this->get_parameter("kalman.q_pos", kalman_q_pos_);
  this->get_parameter("kalman.q_vel", kalman_q_vel_);
  this->get_parameter("kalman.r", kalman_r_);
  this->get_parameter("predict.iterations", predict_iterations_);
  this->get_parameter("bullet.speed", bullet_speed_);
  this->get_parameter("predict.boost.far", boost_far_);
  this->get_parameter("predict.boost.mid", boost_mid_);
  this->get_parameter("predict.boost.near", boost_near_);

  // 注册参数热更新回调
  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&TrackerNode::OnParametersSet, this, std::placeholders::_1));

  // 初始化卡尔曼滤波参数
  kalman_filter_.UpdateQMatrix(kalman_q_pos_, kalman_q_vel_);
  kalman_filter_.UpdateRMatrix(kalman_r_);

  // 初始化发布者和订阅者
  armors_sub_ = this->create_subscription<rm_aim_common::msg::ArmorArray>(
      "/detector/armors", 10,
      std::bind(&TrackerNode::ArmorsCallback, this, std::placeholders::_1));
  
  shooter_sub_ = this->create_subscription<rm_aim_common::msg::Shooter>(
      "/detector/shooter", 10,
      std::bind(&TrackerNode::ShooterCallback, this, std::placeholders::_1));
  
  future_target_pub_ = this->create_publisher<rm_aim_common::msg::Armor>("/tracker/future_target", 10);

  RCLCPP_INFO(this->get_logger(), "Armor tracker node initialized");
}

rcl_interfaces::msg::SetParametersResult TrackerNode::OnParametersSet(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto& param : parameters) {
    if (param.get_name() == "kalman.q_pos") {
      kalman_q_pos_ = param.as_double();
      kalman_filter_.UpdateQMatrix(kalman_q_pos_, kalman_q_vel_);
    } else if (param.get_name() == "kalman.q_vel") {
      kalman_q_vel_ = param.as_double();
      kalman_filter_.UpdateQMatrix(kalman_q_pos_, kalman_q_vel_);
    } else if (param.get_name() == "kalman.r") {
      kalman_r_ = param.as_double();
      kalman_filter_.UpdateRMatrix(kalman_r_);
    } else if (param.get_name() == "predict.iterations") {
      predict_iterations_ = param.as_int();
    } else if (param.get_name() == "bullet.speed") {
      bullet_speed_ = param.as_double();
    } else if (param.get_name() == "predict.boost.far") {
      boost_far_ = param.as_double();
    } else if (param.get_name() == "predict.boost.mid") {
      boost_mid_ = param.as_double();
    } else if (param.get_name() == "predict.boost.near") {
      boost_near_ = param.as_double();
    }
  }
  return result;
}

void TrackerNode::ShooterCallback(const rm_aim_common::msg::Shooter::ConstSharedPtr msg) {
  shooter_ = *msg;
}

void TrackerNode::ArmorsCallback(const rm_aim_common::msg::ArmorArray::ConstSharedPtr msg) {
  if (!shooter_.is_init) {
    has_valid_target_ = false;
    return;
  }

  // 筛选敌方目标
  std::vector<rm_aim_common::msg::Armor> enemy_armors;
  for (const auto& armor : msg->armors) {
    if (armor.is_enemy && armor.state == 0) { // Alive
      enemy_armors.push_back(armor);
    }
  }

  if (enemy_armors.empty()) {
    has_valid_target_ = false;
    return;
  }

  has_valid_target_ = true;
  LockOptimalTarget(enemy_armors);

  // 更新卡尔曼滤波
  if (!kalman_filter_.IsInited()) {
    kalman_filter_.Init(
        rm_aim_common::Point2d(current_target_.x, current_target_.y),
        rm_aim_common::Point2d(current_target_.vel_x, current_target_.vel_y));
    RCLCPP_INFO(this->get_logger(), "Kalman filter initialized for target ID: %d", current_target_.id);
  } else {
    kalman_filter_.Predict();
    kalman_filter_.Update(rm_aim_common::Point2d(current_target_.x, current_target_.y));
  }

  // 预测未来位置
  const rm_aim_common::Point2d future_pos = PredictFuturePosition();

  // 发布预测目标
  rm_aim_common::msg::Armor future_target = current_target_;
  future_target.x = future_pos.x;
  future_target.y = future_pos.y;
  future_target.header = msg->header;
  future_target_pub_->publish(future_target);
}

void TrackerNode::LockOptimalTarget(const std::vector<rm_aim_common::msg::Armor>& armors) {
  const rm_aim_common::Point2d shooter_pos(shooter_.x, shooter_.y);
  float min_dist = 1e9f;
  rm_aim_common::msg::Armor best_target;

  for (const auto& armor : armors) {
    const float dist = rm_aim_common::CalculateDistance(
        shooter_pos, rm_aim_common::Point2d(armor.x, armor.y));
    if (dist < min_dist) {
      min_dist = dist;
      best_target = armor;
    }
  }

  // 如果目标切换，重置卡尔曼滤波
  if (best_target.id != current_target_.id) {
    kalman_filter_.Init(
        rm_aim_common::Point2d(best_target.x, best_target.y),
        rm_aim_common::Point2d(best_target.vel_x, best_target.vel_y));
    RCLCPP_INFO(this->get_logger(), "Switched to target ID: %d", best_target.id);
  }

  current_target_ = best_target;
}

rm_aim_common::Point2d TrackerNode::PredictFuturePosition() {
  const rm_aim_common::Point2d shooter_pos(shooter_.x, shooter_.y);
  rm_aim_common::Point2d future_pos = kalman_filter_.GetCurrentPos();
  float fly_time = 0.0f;
  float dynamic_boost = 1.0f;

   const float extra_delay = 0.9f; 

  // 迭代计算弹道
  for (int i = 0; i < predict_iterations_; ++i) {
    const float dist = rm_aim_common::CalculateDistance(shooter_pos, future_pos);
    fly_time = (dist / bullet_speed_) + extra_delay;

    // 动态增益
    if (dist > 300.0f) {
      dynamic_boost = boost_far_;
    } else if (dist > 150.0f) {
      dynamic_boost = boost_mid_;
    } else {
      dynamic_boost = boost_near_;
    }

    // 基于总时间预测
    future_pos = kalman_filter_.PredictFuturePos(fly_time * dynamic_boost);
  }

  return future_pos;
}

} // namespace rm_aim_tracker
