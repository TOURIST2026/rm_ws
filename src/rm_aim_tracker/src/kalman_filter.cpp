#include "rm_aim_tracker/kalman_filter.h"

namespace rm_aim_tracker {

KalmanFilter::KalmanFilter() {
  r_ = MatrixXf::Constant(1, 1, 0.1f);
  InitMatrices();
}

void KalmanFilter::Init(const rm_aim_common::Point2d& pos, const rm_aim_common::Point2d& vel) {
  is_inited_ = true;
  x_.resize(2);
  x_(0) = pos.x;
  x_(1) = vel.x;
  y_pos_ = pos.y;
  y_vel_ = vel.y;
  p_ = MatrixXf::Zero(2, 2);
  p_(0, 0) = 1.0f;
  p_(1, 1) = 200.0f;
  InitMatrices();
}

void KalmanFilter::InitMatrices() {
  f_ = MatrixXf::Identity(2, 2);
  f_(0, 1) = rm_aim_common::kDt;

  h_ = MatrixXf::Zero(1, 2);
  h_(0, 0) = 1.0f;

  i_ = MatrixXf::Identity(2, 2);

  q_ = MatrixXf::Zero(2, 2);
  q_(0, 0) = q_pos_ * rm_aim_common::kDt * rm_aim_common::kDt;
  q_(1, 1) = q_vel_;

  r_ = MatrixXf::Identity(1, 1) * r_;
}

void KalmanFilter::Predict() {
  if (!is_inited_) return;
  x_ = f_ * x_;
  p_ = f_ * p_ * f_.transpose() + q_;
}

void KalmanFilter::Update(const rm_aim_common::Point2d& observe_pos) {
  if (!is_inited_) return;
  VectorXf z(1);
  z << observe_pos.x;

  VectorXf y = z - h_ * x_;
  MatrixXf s = h_ * p_ * h_.transpose() + r_;
  MatrixXf k = p_ * h_.transpose() * s.inverse();

  x_ = x_ + k * y;
  p_ = (i_ - k * h_) * p_;

  y_pos_ = observe_pos.y;
}

rm_aim_common::Point2d KalmanFilter::PredictFuturePos(float time) const {
  if (!is_inited_) return rm_aim_common::Point2d(0.0f, 0.0f);
  MatrixXf f_t = MatrixXf::Identity(2, 2);
  f_t(0, 1) = time;
  VectorXf x_future = f_t * x_;
  return rm_aim_common::Point2d(x_future(0), y_pos_);
}

rm_aim_common::Point2d KalmanFilter::GetCurrentPos() const {
  return is_inited_ ? rm_aim_common::Point2d(x_(0), y_pos_) : rm_aim_common::Point2d(0.0f, 0.0f);
}

rm_aim_common::Point2d KalmanFilter::GetCurrentVel() const {
  return is_inited_ ? rm_aim_common::Point2d(x_(1), y_vel_) : rm_aim_common::Point2d(0.0f, 0.0f);
}

void KalmanFilter::UpdateQMatrix(float q_pos, float q_vel) {
  q_pos_ = q_pos;
  q_vel_ = q_vel;
  q_(0, 0) = q_pos_ * rm_aim_common::kDt * rm_aim_common::kDt;
  q_(1, 1) = q_vel_;
}

void KalmanFilter::UpdateRMatrix(float r) {
  r_(0, 0) = r;
}

void KalmanFilter::UpdateInitialP(float p_pos, float p_vel) {
  if (!is_inited_) {
    p_(0, 0) = p_pos;
    p_(1, 1) = p_vel;
  }
}

} // namespace rm_aim_tracker
