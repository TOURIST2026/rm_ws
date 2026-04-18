#include "rm_aim_controller/controller_node.h"
#include <thread>
#include <chrono>

namespace rm_aim_controller {

ControllerNode::ControllerNode() : Node("aim_controller") {
  this->declare_parameter("serial.port", "/dev/pts/5");
  this->declare_parameter("serial.baud_rate", 115200);
  this->declare_parameter("aim.angle_tolerance", 90.0f);
  this->declare_parameter("aim.hit_times_to_destroy", 10);
  this->declare_parameter("aim.friendly_danger_angle", 10.0f);
  this->declare_parameter("aim.new_target_fire_delay", 0);
  this->declare_parameter("fire.rate", 3);

  this->get_parameter("serial.port", serial_port_name_);
  this->get_parameter("serial.baud_rate", serial_baud_rate_);
  this->get_parameter("aim.angle_tolerance", angle_error_tolerance_);
  this->get_parameter("aim.hit_times_to_destroy", hit_times_to_destroy_);
  this->get_parameter("aim.friendly_danger_angle", friendly_danger_angle_);
  this->get_parameter("aim.new_target_fire_delay", new_target_fire_delay_);
  this->get_parameter("fire.rate", fire_rate_);

  param_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&ControllerNode::OnParametersSet, this, std::placeholders::_1));

  if (!RestartSerialPort()) {
    rclcpp::shutdown();
    return;
  }

  future_target_sub_ = this->create_subscription<rm_aim_common::msg::Armor>(
      "/tracker/future_target", 10,
      std::bind(&ControllerNode::FutureTargetCallback, this, std::placeholders::_1));
  
  armors_sub_ = this->create_subscription<rm_aim_common::msg::ArmorArray>(
      "/detector/armors", 10,
      std::bind(&ControllerNode::ArmorsCallback, this, std::placeholders::_1));
  
  shooter_sub_ = this->create_subscription<rm_aim_common::msg::Shooter>(
      "/detector/shooter", 10,
      std::bind(&ControllerNode::ShooterCallback, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "Aim controller node initialized");
}

bool ControllerNode::RestartSerialPort() {
  std::lock_guard<std::mutex> lock(serial_mutex_);

  if (serial_port_) {
    serial_port_->close();
    serial_port_.reset();
    RCLCPP_INFO(this->get_logger(), "Old serial port closed");
  }

  try {
    RCLCPP_INFO(this->get_logger(), "Restarting serial port: %s @ %d baud",
                serial_port_name_.c_str(), serial_baud_rate_);
    serial_port_ = std::make_unique<robot::RobotSerial>(serial_port_name_, serial_baud_rate_);
    serial_port_->spin(true);
    RCLCPP_INFO(this->get_logger(), "Serial port restarted successfully!");
    return true;
  } catch (const sp::SerialException& e) {
    RCLCPP_FATAL(this->get_logger(), "Failed to restart serial port: %s", e.what());
    RCLCPP_FATAL(this->get_logger(), "Please check: 1) Serial port exists 2) Permissions 3) Not occupied");
    return false;
  }
}

rcl_interfaces::msg::SetParametersResult ControllerNode::OnParametersSet(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  bool need_restart_serial = false;

  for (const auto& param : parameters) {
    if (param.get_name() == "serial.port") {
      serial_port_name_ = param.as_string();
      RCLCPP_INFO(this->get_logger(), "Updated serial.port: %s", serial_port_name_.c_str());
      need_restart_serial = true;
    } else if (param.get_name() == "serial.baud_rate") {
      serial_baud_rate_ = param.as_int();
      RCLCPP_INFO(this->get_logger(), "Updated serial.baud_rate: %d", serial_baud_rate_);
      need_restart_serial = true;
    } 
    else if (param.get_name() == "aim.angle_tolerance") {
      angle_error_tolerance_ = param.as_double();
      RCLCPP_INFO(this->get_logger(), "Updated aim.angle_tolerance: %.2f", angle_error_tolerance_);
    } else if (param.get_name() == "aim.hit_times_to_destroy") {
      hit_times_to_destroy_ = param.as_int();
      RCLCPP_INFO(this->get_logger(), "Updated aim.hit_times_to_destroy: %d", hit_times_to_destroy_);
    } else if (param.get_name() == "aim.friendly_danger_angle") {
      friendly_danger_angle_ = param.as_double();
      RCLCPP_INFO(this->get_logger(), "Updated aim.friendly_danger_angle: %.2f", friendly_danger_angle_);
    } else if (param.get_name() == "aim.new_target_fire_delay") {
      new_target_fire_delay_ = param.as_int();
      RCLCPP_INFO(this->get_logger(), "Updated aim.new_target_fire_delay: %d", new_target_fire_delay_);
    } else if (param.get_name() == "fire.rate") {
      fire_rate_ = param.as_int();
      RCLCPP_INFO(this->get_logger(), "Updated fire.rate: %d", fire_rate_);
    }
  }

  if (need_restart_serial) {
    RCLCPP_WARN(this->get_logger(), "Serial parameters changed, restarting serial port...");
    RCLCPP_WARN(this->get_logger(), "Note: This will cause a short communication interruption!");
    if (!RestartSerialPort()) {
      result.successful = false;
      result.reason = "Failed to restart serial port";
    }
  }

  return result;
}

void ControllerNode::ShooterCallback(const rm_aim_common::msg::Shooter::ConstSharedPtr msg) {
  shooter_ = *msg;
}

void ControllerNode::ArmorsCallback(const rm_aim_common::msg::ArmorArray::ConstSharedPtr msg) {
  all_targets_ = msg->armors;
}

void ControllerNode::FutureTargetCallback(const rm_aim_common::msg::Armor::ConstSharedPtr msg) {
  if (!shooter_.is_init) {
    has_valid_target_ = false;
    return;
  }

  has_valid_target_ = true;

  if (msg->id != current_target_.id) {
    current_target_lock_frame_ = 0;
    RCLCPP_INFO(this->get_logger(), "Switched to new target ID: %d | Fire delay: %d frames",
                msg->id, new_target_fire_delay_);
  } else {
    current_target_lock_frame_++;
  }

  current_target_ = *msg;
  CheckTargetState();

  if (current_target_.state != 0) { 
    has_valid_target_ = false;
    return;
  }

  ShootControl(rm_aim_common::Point2d(msg->x, msg->y));
  frame_count_++;
}

void ControllerNode::ShootControl(const rm_aim_common::Point2d& future_pos) {
  const rm_aim_common::Point2d shooter_pos(shooter_.x, shooter_.y);

  const float aim_angle = future_pos.ImageToSimAngle(shooter_pos);
  const float real_target_angle = 
      rm_aim_common::Point2d(current_target_.x, current_target_.y).ImageToSimAngle(shooter_pos);
  const float angle_error = fabs(aim_angle - real_target_angle);

  SendTurnCmd(aim_angle);

  const bool fire_rate_ok = (frame_count_ % fire_rate_ == 0);
  const bool aim_ok = (angle_error <= angle_error_tolerance_);
  const bool friendly_safe = !IsFriendlyInDanger(future_pos);
  const bool delay_ok = (current_target_lock_frame_ >= new_target_fire_delay_);

  if (fire_rate_ok && aim_ok && friendly_safe && delay_ok) {
    std::this_thread::sleep_for(std::chrono::microseconds(1000));
    SendFireCmd();
    current_target_.hit_count++;
    RCLCPP_INFO(this->get_logger(), 
                "FIRE at target ID: %d | Lock frame: %d | Angle error: %.2f° | Hit count: %d",
                current_target_.id, current_target_lock_frame_, angle_error, current_target_.hit_count);
  } else if (!delay_ok) {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for Kalman converge: %d/%d",
                 current_target_lock_frame_, new_target_fire_delay_);
  } else if (!friendly_safe) {
    RCLCPP_WARN(this->get_logger(), "Hold fire due to friendly nearby!");
  }
}

bool ControllerNode::IsFriendlyInDanger(const rm_aim_common::Point2d& aim_pos) const {
  if (!has_valid_target_) return false;

  const rm_aim_common::Point2d shooter_pos(shooter_.x, shooter_.y);
  const float aim_angle = aim_pos.ImageToSimAngle(shooter_pos);
  const float enemy_dist = rm_aim_common::CalculateDistance(
      shooter_pos, rm_aim_common::Point2d(current_target_.x, current_target_.y));

  for (const auto& target : all_targets_) {
    if (target.is_enemy || target.state != 0) continue;

    const float friendly_dist = rm_aim_common::CalculateDistance(
        shooter_pos, rm_aim_common::Point2d(target.x, target.y));
    if (friendly_dist >= enemy_dist) continue; // 友方比敌方远，安全

    const float friendly_angle = 
        rm_aim_common::Point2d(target.x, target.y).ImageToSimAngle(shooter_pos);
    float angle_diff = fabs(aim_angle - friendly_angle);
    if (angle_diff > 180.0f) angle_diff = 360.0f - angle_diff;

    if (angle_diff < friendly_danger_angle_) {
      RCLCPP_WARN(this->get_logger(), 
                  "Friendly in danger! ID: %d | Dist: %.1fpx | Angle diff: %.2f°",
                  target.id, friendly_dist, angle_diff);
      return true;
    }
  }

  return false;
}

void ControllerNode::CheckTargetState() {
  if (current_target_.hit_count >= hit_times_to_destroy_) {
    bool target_exist = false;
    for (const auto& t : all_targets_) {
      if (t.id == current_target_.id && t.state == 0) {
        target_exist = true;
        break;
      }
    }

    if (!target_exist) {
      current_target_.state = 1; // Dead
      RCLCPP_INFO(this->get_logger(), "Target ID: %d destroyed! Final hit count: %d",
                  current_target_.id, current_target_.hit_count);
    } else {
      RCLCPP_WARN(this->get_logger(), 
                  "Target ID: %d hit count reached but still exists, continuing tracking",
                  current_target_.id);
    }
  }
}

void ControllerNode::SendTurnCmd(float angle) {
  if (angle < -180.0f || angle > 180.0f) {
    return;
  }

  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (serial_port_) {
    uint8_t cmd[5] = {0};
    cmd[0] = 0x01;
    rm_aim_common::FloatToLittleEndian(angle, &cmd[1]);
    serial_port_->getSerial()->writeBytes(cmd, 5);
  }
}

void ControllerNode::SendFireCmd() {
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (serial_port_) {
    uint8_t cmd = 0x02;
    int ret = serial_port_->getSerial()->writeBytes(&cmd, 1);
    RCLCPP_INFO(this->get_logger(), "Send fire cmd! ret=%d", ret);
  } else {
    RCLCPP_ERROR(this->get_logger(), "serial_port_ is NULL! Fire cmd not sent!");
  }
}



} // namespace rm_aim_controller
 