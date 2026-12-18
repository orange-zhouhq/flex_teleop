// SPDX-License-Identifier: BSD-3-Clause
#include "flex_teleop/qp_ik_backend.hpp"

#include <algorithm>

namespace flex_teleop {
namespace {

Eigen::Isometry3d toEigen(const Pose& p) {
  Eigen::Matrix4d m;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      m(r, c) = p.m[r * 4 + c];
    }
  }
  return Eigen::Isometry3d(m);
}

void fromEigen(const Eigen::Isometry3d& T, Pose& out) {
  const Eigen::Matrix4d m = T.matrix();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      out.m[r * 4 + c] = m(r, c);
    }
  }
}

flex_qp_ik::FlexQpIkOptions makeOptions(const QpIkBackend::Config& cfg) {
  using Options = flex_qp_ik::FlexQpIkOptions;
  Options opts = Options::forServo(cfg.tick_s);
  if (cfg.one_shot) {
    opts.servo.max_iterations = 200;
    opts.servo.solve_step_s = 3e-2;
    opts.task.pos_gain_per_step = 0.95;
    opts.task.rot_gain_per_step = 0.95;
    opts.damping.enable_adaptive_damping = false;
  } else {
    opts.task.pos_gain_per_step = cfg.pos_gain_per_step;
    opts.task.rot_gain_per_step = cfg.rot_gain_per_step;
    opts.servo.max_iterations = std::max(1, cfg.servo_iterations);
  }
  const double qd = std::max(0.1, cfg.qd_max_rad_s);
  const double qd_wrist = std::max(0.1, cfg.wrist_qd_max_rad_s);
  opts.safety.qd_max.fill(qd);
  for (int i = 4; i < 7; ++i) {
    opts.safety.qd_max[i] = qd_wrist;
  }
  opts.safety.qd_min = opts.safety.qd_max;
  for (double& v : opts.safety.qd_min) {
    v = -v;
  }
  opts.arm_angle.enable_arm_angle = cfg.enable_arm_angle;
  opts.arm_angle.capture_current = cfg.arm_angle_capture_current;
  opts.arm_angle.desired_psi_rad = cfg.arm_angle_desired_rad;
  opts.arm_angle.k_arm_angle = cfg.arm_angle_k;
  opts.arm_angle.w_arm_angle = cfg.arm_angle_w;
  opts.arm_angle.min_conditioning = cfg.arm_angle_min_conditioning;
  opts.arm_angle.max_psi_rate_rad_s = cfg.arm_angle_max_rate_rad_s;
  opts.safety.enable_wrist_sing_barrier = cfg.enable_wrist_sing_barrier;
  opts.safety.wrist_sing_index = cfg.wrist_sing_index;
  return opts;
}

}  // namespace

QpIkBackend::QpIkBackend(const Config& cfg)
    : ik_(cfg.geometry, makeOptions(cfg)) {}

bool QpIkBackend::solve(const Pose& T_target, const double q_hint[kDof],
                        const double q_lower[kDof], const double q_upper[kDof],
                        double dt_s, double q_out[kDof]) {
  // 限位由几何在构造时注入，这里的两组参数仅用于满足 IKBackend 契约。
  (void)q_lower;
  (void)q_upper;
  (void)dt_s;

  flex_qp_ik::JointArray q_hint_arr{};
  for (int i = 0; i < kDof; ++i) {
    q_hint_arr[i] = q_hint[i];
  }

  const flex_qp_ik::FlexQpIkSolution sol = ik_.solve(toEigen(T_target), q_hint_arr);
  diag_ = sol.diag;

  if (!sol.ok) {
    return false;  // 调用方据此 HOLD
  }
  for (int i = 0; i < kDof; ++i) {
    q_out[i] = sol.q[i];
  }
  return true;
}

void QpIkBackend::setLockedRows(const std::array<double, 6>& row_free) {
  ik_.setLockedRows(row_free);
}

void QpIkBackend::releaseLockedRows() {
  const std::array<double, 6> all_soft{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  if (ik_.lockedRows() != all_soft) {
    ik_.setLockedRows(all_soft);
  }
}

const std::array<double, 6>& QpIkBackend::lockedRows() const {
  return ik_.lockedRows();
}

void QpIkBackend::fk(const double q[kDof], Pose& T_out) const {
  flex_qp_ik::JointArray q_arr{};
  for (int i = 0; i < kDof; ++i) {
    q_arr[i] = q[i];
  }
  fromEigen(ik_.model().fkMoveItQ(q_arr), T_out);
}

}  // namespace flex_teleop
