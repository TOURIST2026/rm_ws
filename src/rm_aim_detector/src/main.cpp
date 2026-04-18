#include "rm_aim_detector/detector_node.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rm_aim_detector::DetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}