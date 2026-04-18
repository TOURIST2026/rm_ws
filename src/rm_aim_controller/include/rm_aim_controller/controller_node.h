#ifndef RM_AIM_CONTROLLER_CONTROLLER_NODE_H
#define RM_AIM_CONTROLLER_CONTROLLER_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <serialPro/robotComm.h>
#include "rm_aim_common/msg/armor.hpp"
#include "rm_aim_common/msg/armor_array.hpp"
#include "rm_aim_common/msg/shooter.hpp"
#include "rm_aim_common/common.h"
#include <mutex>  

namespace rm_aim_controller {
class ControllerNode : public rclcpp::Node {
 public:
  ControllerNode();
  ~ControllerNode() override = default;

 private:
  // ROS2 回调
  void FutureTargetCallback(const rm_aim_common::msg::Armor::ConstSharedPtr msg);
  void ArmorsCallback(const rm_aim_common::msg::ArmorArray::ConstSharedPtr msg);
  void ShooterCallback(const rm_aim_common::msg::Shooter::ConstSharedPtr msg);

  // 控制逻辑
  void ShootControl(const rm_aim_common::Point2d& future_pos);
  bool IsFriendlyInDanger(const rm_aim_common::Point2d& aim_pos) const;
  void CheckTargetState();

  // 串口操作
  void SendTurnCmd(float angle);
  void SendFireCmd();
  bool RestartSerialPort();  

  // 发布者和订阅者
  rclcpp::Subscription<rm_aim_common::msg::Armor>::SharedPtr future_target_sub_;
  rclcpp::Subscription<rm_aim_common::msg::ArmorArray>::SharedPtr armors_sub_;
  rclcpp::Subscription<rm_aim_common::msg::Shooter>::SharedPtr shooter_sub_;

  // 串口
  std::unique_ptr<robot::RobotSerial> serial_port_;
  std::mutex serial_mutex_;  
  // 数据
  rm_aim_common::msg::Shooter shooter_;
  rm_aim_common::msg::Armor current_target_;
  std::vector<rm_aim_common::msg::Armor> all_targets_;
  bool has_valid_target_ = false;
  int current_target_lock_frame_ = 0;
  int frame_count_ = 0;

  // 参数
  std::string serial_port_name_ = "/dev/pts/5";
  int serial_baud_rate_ = 115200;
  float angle_error_tolerance_ = 90.0f;
  int hit_times_to_destroy_ = 10;
  float friendly_danger_angle_ = 10.0f;
  int new_target_fire_delay_ = 0;
  int fire_rate_ = 3;

  // 参数回调
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rcl_interfaces::msg::SetParametersResult OnParametersSet(
      const std::vector<rclcpp::Parameter>& parameters);
};
} // namespace rm_aim_controller

#endif // RM_AIM_CONTROLLER_CONTROLLER_NODE_H