#ifndef RM_AIM_COMMON_COMMON_H
#define RM_AIM_COMMON_COMMON_H

#include <cmath>
#include <opencv2/opencv.hpp>

namespace rm_aim_common {

constexpr float kPi = M_PI;
constexpr int kFrameRate = 30;
constexpr float kDt = 1.0f / kFrameRate;
constexpr int kImageWidth = 1152;
constexpr int kImageHeight = 648;

// 颜色枚举
enum class Color {
  kRed,
  kBlue,
  kUnknown
};

// 目标状态枚举
enum class TargetState {
  kAlive,
  kDead,
  kUnknown
};

// 2D点结构体
struct Point2d {
  float x = 0.0f;
  float y = 0.0f;

  Point2d() = default;
  Point2d(float x_val, float y_val) : x(x_val), y(y_val) {}
  Point2d(const cv::Point& cv_pt) : x(static_cast<float>(cv_pt.x)), y(static_cast<float>(cv_pt.y)) {}

  // 转换为模拟角度（发射装置为原点）
  float ImageToSimAngle(const Point2d& shooter) const {
    const float dx = this->x - shooter.x;
    const float dy = this->y - shooter.y;
    const float rad = atan2(-dy, dx);
    float deg = rad * 180.0f / kPi;
    deg = fmod(deg + 180.0f, 360.0f) - 180.0f;
    return std::clamp(deg, -180.0f, 180.0f);
  }
};

// 工具函数
inline float CalculateDistance(const Point2d& p1, const Point2d& p2) {
  const float dx = p1.x - p2.x;
  const float dy = p1.y - p2.y;
  return std::sqrt(dx * dx + dy * dy);
}

// 颜色阈值
inline void GetColorThreshold(Color color, cv::Scalar& low, cv::Scalar& high) {
  if (color == Color::kRed) {
    low = cv::Scalar(0, 100, 100);
    high = cv::Scalar(180, 255, 255);
  } else if (color == Color::kBlue) {
    low = cv::Scalar(90, 50, 50);
    high = cv::Scalar(120, 255, 255);
  } else {
    low = high = cv::Scalar(0, 0, 0);
  }
}

// 红色掩码（处理HSV红色跨0度问题）
inline cv::Mat GetRedMask(const cv::Mat& hsv_img) {
  cv::Mat mask1, mask2, mask;
  cv::inRange(hsv_img, cv::Scalar(0, 100, 100), cv::Scalar(10, 255, 255), mask1);
  cv::inRange(hsv_img, cv::Scalar(170, 100, 100), cv::Scalar(180, 255, 255), mask2);
  cv::bitwise_or(mask1, mask2, mask);
  return mask;
}

// Float转小端4字节
inline void FloatToLittleEndian(float f, uint8_t bytes[4]) {
  union {
    float val;
    uint8_t raw[4];
  } u;
  u.val = f;
  bytes[0] = u.raw[0];
  bytes[1] = u.raw[1];
  bytes[2] = u.raw[2];
  bytes[3] = u.raw[3];
}

} // namespace rm_aim_common

#endif // RM_AIM_COMMON_COMMON_H
