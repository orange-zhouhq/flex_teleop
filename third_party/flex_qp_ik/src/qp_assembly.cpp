// SPDX-License-Identifier: BSD-3-Clause
#include "flex_qp_ik/qp_assembly.hpp"

#include <algorithm>
#include <cmath>

namespace flex_qp_ik
{

void buildLimitBox(
  const srs_dh_model::SrsGeometry & geometry,
  const JointArray & q,
  const LimitBoxOptions & options,
  Eigen::VectorXd & l_box,
  Eigen::VectorXd & u_box)
{
  const double k = options.barrier_gain;
  const double eps = options.margin_rad;

  for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
    // 速度限幅是基础上下界。
    double lower = options.qd_min[i];
    double upper = options.qd_max[i];

    // 位置限位屏障：把"离限位还有多远"折算成"本帧允许朝该方向走多快"。
    // 关节已越过 (q_min + ε) 时，下界变成正值 → 强制朝外走（主动退让）。
    lower = std::max(lower, -k * (q[i] - geometry.lower[i] - eps));
    upper = std::min(upper, k * (geometry.upper[i] - eps - q[i]));

    // 两侧屏障可能互相矛盾（关节被挤在宽度 < 2ε 的区间内，或配置本身
    // qd_min > qd_max）。此时取中点：QP 需要可行域，这是"最不坏"的折中。
    if (lower > upper) {
      const double mid = 0.5 * (lower + upper);
      lower = mid;
      upper = mid;
    }
    l_box[static_cast<Eigen::Index>(i)] = lower;
    u_box[static_cast<Eigen::Index>(i)] = upper;
  }
}

int countLockedRows(const std::array<double, 6> & row_free)
{
  int n = 0;
  for (double v : row_free) {
    if (v < 0.5) {
      ++n;
    }
  }
  return n;
}

int buildLockedTaskRows(
  const Eigen::Matrix<double, 6, srs_dh_model::kArmDoF> & J,
  const Eigen::Matrix<double, 6, 1> & twist_des,
  const std::array<double, 6> & row_free,
  Eigen::Matrix<double, 6, srs_dh_model::kArmDoF> & A,
  Eigen::Matrix<double, 6, 1> & b)
{
  const int n = countLockedRows(row_free);
  A.setZero();
  b.setZero();
  int row = 0;
  for (int i = 0; i < 6; ++i) {
    if (row_free[static_cast<std::size_t>(i)] < 0.5) {
      A.row(row) = J.row(i);
      b[row] = twist_des[i];
      ++row;
    }
  }
  return n;
}

}  // namespace flex_qp_ik
