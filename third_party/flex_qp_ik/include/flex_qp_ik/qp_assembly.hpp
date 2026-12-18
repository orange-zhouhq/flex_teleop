// SPDX-License-Identifier: BSD-3-Clause
//
// QP 纯装配层：限位 box 与硬任务行（locked rows）。
//
// 只读 geometry/q/J/twist，输出 QP 边界与等式行；无状态、无堆分配、无 ROS。
// locked row：row_free[i] < 0.5 表示 J_i·q̇ = twist_i。

#ifndef FLEX_QP_IK__QP_ASSEMBLY_HPP_
#define FLEX_QP_IK__QP_ASSEMBLY_HPP_

#include <array>

#include <Eigen/Core>

#include "srs_dh_model/srs_geometry.hpp"
#include "flex_qp_ik/types.hpp"

namespace flex_qp_ik
{

/// 限位屏障参数。与 FlexQpIkOptions 解耦，便于单测不同配置。
struct LimitBoxOptions
{
  JointArray qd_min{-2.0, -2.0, -2.0, -2.0, -2.0, -2.0, -2.0};
  JointArray qd_max{2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0};
  /// k_lim [1/s]：进入 ε 带后最多用 k·(距离) rad/s 靠近限位。
  double barrier_gain{2.0};
  /// ε [rad]：距限位多远开始刹车。
  double margin_rad{0.02};
};

/// 组装 box 约束：速度限幅 ∩ 位置限位屏障。两侧挤压时取中点以保证可行。
/// l_box/u_box 必须是 7 维（调用方负责 resize）。
void buildLimitBox(
  const srs_dh_model::SrsGeometry & geometry,
  const JointArray & q,
  const LimitBoxOptions & options,
  Eigen::VectorXd & l_box,
  Eigen::VectorXd & u_box);

/// 统计 row_free 中的硬行数（< 0.5 视为硬行）。
int countLockedRows(const std::array<double, 6> & row_free);

/// 由 locked rows 组装等式约束 A·q̇ = b。
///  输出是固定尺寸，不 resize、不分配：A 为 6×7、b 为 6，
///   只有前 n_locked 行有效（调用方按返回值取 topRows/head）。
/// @return n_locked（0..6）
int buildLockedTaskRows(
  const Eigen::Matrix<double, 6, srs_dh_model::kArmDoF> & J,
  const Eigen::Matrix<double, 6, 1> & twist_des,
  const std::array<double, 6> & row_free,
  Eigen::Matrix<double, 6, srs_dh_model::kArmDoF> & A,
  Eigen::Matrix<double, 6, 1> & b);

}  // namespace flex_qp_ik

#endif  // FLEX_QP_IK__QP_ASSEMBLY_HPP_
