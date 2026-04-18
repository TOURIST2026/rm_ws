#ifndef RM_AIM_TRACKER_KALMAN_FILTER_H
#define RM_AIM_TRACKER_KALMAN_FILTER_H

#include <eigen3/Eigen/Dense>
#include "rm_aim_common/common.h"

namespace rm_aim_tracker {

using Eigen::MatrixXf;
using Eigen::VectorXf;

class KalmanFilter {
 public:
  KalmanFilter();
  ~KalmanFilter() = default;

  void Init(const rm_aim_common::Point2d& pos, const rm_aim_common::Point2d& vel);
  void Predict();
  void Update(const rm_aim_common::Point2d& observe_pos);
  rm_aim_common::Point2d PredictFuturePos(float time) const;
  rm_aim_common::Point2d GetCurrentPos() const;
  rm_aim_common::Point2d GetCurrentVel() const;
  bool IsInited() const { return is_inited_; }

  void UpdateQMatrix(float q_pos, float q_vel);
  void UpdateRMatrix(float r);
  void UpdateInitialP(float p_pos, float p_vel);

 private:
  void InitMatrices();

  bool is_inited_ = false;
  VectorXf x_; 
  float y_pos_ = 0.0f;
  float y_vel_ = 0.0f;

  // 矩阵
  MatrixXf f_; 
  MatrixXf h_; 
  MatrixXf p_; 
  MatrixXf q_; 
  MatrixXf r_; 
  MatrixXf i_; 

  // 当前参数值
  float q_pos_ = 0.1f;
  float q_vel_ = 1.5f;

};

} // namespace rm_aim_tracker

#endif // RM_AIM_TRACKER_KALMAN_FILTER_H