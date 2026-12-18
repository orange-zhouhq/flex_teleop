// SPDX-License-Identifier: BSD-3-Clause
//
// 参考 IK 后端：S-R-S 7 轴速度级 QP（flex_qp_ik）。
//
// 本适配层只做三件事：
//   1. Pose(double[16]) <-> Eigen::Isometry3d
//   2. double[7] <-> flex_qp_ik::JointArray
//   3. 把 FlexQpIkSolution 映射为 IKBackend 的 bool 契约
//
// 不引入任何机器人型号或标定假设，几何由使用方通过 Config 注入。
//
#pragma once

#include <array>
#include <limits>

#include "flex_qp_ik/flex_qp_ik.hpp"
#include "flex_teleop/ik_backend.hpp"
#include "srs_dh_model/srs_dh_model.hpp"

namespace flex_teleop {

class QpIkBackend : public IKBackend {
 public:
  struct Config {
    /// S-R-S DH 几何。必须已填 lower/upper，否则构造函数抛异常。
    srs_dh_model::SrsGeometry geometry;

    /// 控制周期（秒）。决定积分步长，200Hz → 5e-3。
    double tick_s{5e-3};

    /// true = 一次性离线求解（单次调用内部多步迭代收敛）；
    /// false = 伺服模式（200Hz 回路，每拍一次 QP + 一步积分）。
    bool one_shot{false};

    /// 每拍消除位置/姿态误差的比例（0.5 = 一个 tick 消一半，≈100/s）。
    /// 提高可减小伺服跟随滞后；接近 1 易振荡。
    double pos_gain_per_step{0.5};
    double rot_gain_per_step{0.5};
    /// 单次 solve() 内的 QP 迭代次数（伺服默认 1）。
    /// >1 输出更接近目标，但每拍 QP 次数增加，实时性风险随之上升。
    int servo_iterations{1};

    /// 伺服速度上限 [rad/s]。每拍位移被它钳住，是"快/慢"的直接来源。
    double qd_max_rad_s{2.0};
    /// 腕部（joint5..7，零基 4..6）单独限速 [rad/s]。
    double wrist_qd_max_rad_s{2.0};
    /// 臂角零空间任务（纯零空间 rank-1 投影，首次求解捕获当前臂角作为参考）。
    bool enable_arm_angle{false};
    bool arm_angle_capture_current{true};
    double arm_angle_desired_rad{0.0};
    double arm_angle_k{2.0};
    double arm_angle_w{0.2};
    double arm_angle_min_conditioning{0.087};
    double arm_angle_max_rate_rad_s{1.0};
    /// 腕部奇异软势垒（R-P-R 中间腕轴，例如 7 轴球形腕的 J6 / 0-based 5）。
    /// 默认关闭；由调用方按机型打开并指定索引。
    bool enable_wrist_sing_barrier{false};
    std::size_t wrist_sing_index{flex_qp_ik::kAutoJointIndex};
  };

  explicit QpIkBackend(const Config& cfg);

  bool solve(const Pose& T_target,
             const double q_hint[kDof],
             const double q_lower[kDof],
             const double q_upper[kDof],
             double dt_s,
             double q_out[kDof]) override;

  void fk(const double q[kDof], Pose& T_out) const override;

  Solver kind() const override { return Solver::kQp; }
  const char* name() const override { return "srs_qp_ik"; }

  /// 新会话：清除臂角参考，下一次有效求解重新捕获。
  void resetArmAngleReference() { ik_.resetArmAngleReference(); }
  /// 新会话：清除目标运动参考，避免跨会话误判目标静止。
  void resetTargetReference() { ik_.resetTargetReference(); }

  /// 最近一次求解的诊断（迭代次数、耗时、是否撞上限等）。
  const flex_qp_ik::FlexQpIkDiagnostics& diagnostics() const { return diag_; }

  /// 设置硬任务行（< 0.5 = 硬等式）；会重建 QP，配置期调用。
  void setLockedRows(const std::array<double, 6>& row_free);
  /// 释放全部硬任务行（改为软行）；幂等，配置期调用。
  void releaseLockedRows();
  /// 当前硬任务行掩码。
  const std::array<double, 6>& lockedRows() const;

 private:
  flex_qp_ik::FlexQpIk ik_;
  flex_qp_ik::FlexQpIkDiagnostics diag_{};
};

}  // namespace flex_teleop
