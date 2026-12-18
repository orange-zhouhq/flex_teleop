// SPDX-License-Identifier: Apache-2.0
#include "flex_teleop/end_effector_admittance.hpp"

#include <algorithm>
#include <cmath>

#include "flex_teleop/pose_math.hpp"

namespace flex_teleop
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

void rotMatFromRotvec(const double w[3], double R[9])
{
  const double theta =
    std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  if (theta < 1e-12) {
    const double I[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    std::copy(I, I + 9, R);
    return;
  }
  const double x = w[0] / theta;
  const double y = w[1] / theta;
  const double z = w[2] / theta;
  // K = [0 -z y; z 0 -x; -y x 0]
  const double K[9] = {0, -z, y, z, 0, -x, -y, x, 0};
  double K2[9]{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double s = 0.0;
      for (int k = 0; k < 3; ++k) {
        s += K[r * 3 + k] * K[k * 3 + c];
      }
      K2[r * 3 + c] = s;
    }
  }
  const double s = std::sin(theta);
  const double one_c = 1.0 - std::cos(theta);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const double eye = (r == c) ? 1.0 : 0.0;
      R[r * 3 + c] = eye + s * K[r * 3 + c] + one_c * K2[r * 3 + c];
    }
  }
}

void rotvecFromMat(const double R[9], double w[3])
{
  const double cos_theta =
    std::clamp((R[0] + R[4] + R[8] - 1.0) * 0.5, -1.0, 1.0);
  const double theta = std::acos(cos_theta);
  const double v[3] = {R[7] - R[5], R[2] - R[6], R[3] - R[1]};
  const double sin_theta = 0.5 * std::sqrt(
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (sin_theta > 1e-6) {
    const double k = theta / (2.0 * sin_theta);
    for (int i = 0; i < 3; ++i) {
      w[i] = v[i] * k;
    }
  } else if (cos_theta > 0.0) {
    // 小角度：w ≈ 0.5 * vee(R - R^T)
    for (int i = 0; i < 3; ++i) {
      w[i] = 0.5 * v[i];
    }
  } else {
    // 接近 π：从对角线取轴（实际增量不应到达，保底不产生 NaN）
    double axis[3] = {
      std::sqrt(std::max(0.0, (R[0] + 1.0) * 0.5)),
      std::sqrt(std::max(0.0, (R[4] + 1.0) * 0.5)),
      std::sqrt(std::max(0.0, (R[8] + 1.0) * 0.5))};
    const int m = (axis[0] >= axis[1] && axis[0] >= axis[2]) ? 0 :
      (axis[1] >= axis[2] ? 1 : 2);
    if (axis[m] > 1e-12) {
      if (m == 0) {
        axis[1] = std::copysign(axis[1], R[1] + R[3]);
        axis[2] = std::copysign(axis[2], R[2] + R[6]);
      } else if (m == 1) {
        axis[0] = std::copysign(axis[0], R[1] + R[3]);
        axis[2] = std::copysign(axis[2], R[5] + R[7]);
      } else {
        axis[0] = std::copysign(axis[0], R[2] + R[6]);
        axis[1] = std::copysign(axis[1], R[5] + R[7]);
      }
    }
    for (int i = 0; i < 3; ++i) {
      w[i] = theta * axis[i];
    }
  }
}

void poseRToMat(const flex_teleop::Pose & p, double R[9])
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R[r * 3 + c] = p.m[r * 4 + c];
    }
  }
}

void matToPoseR(const double R[9], flex_teleop::Pose * p)
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      p->m[r * 4 + c] = R[r * 3 + c];
    }
  }
}

void mul3(const double A[9], const double B[9], double C[9])
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double s = 0.0;
      for (int k = 0; k < 3; ++k) {
        s += A[r * 3 + k] * B[k * 3 + c];
      }
      C[r * 3 + c] = s;
    }
  }
}

void transpose3(const double A[9], double AT[9])
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      AT[r * 3 + c] = A[c * 3 + r];
    }
  }
}

}  // namespace

EndEffectorAdmittance::EndEffectorAdmittance()
: EndEffectorAdmittance(Config{})
{
}

EndEffectorAdmittance::EndEffectorAdmittance(Config cfg)
: cfg_(cfg)
{
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(cfg_.mass[i]) || cfg_.mass[i] <= 1e-6) {
      cfg_.mass[i] = 1.0;
    }
    if (!std::isfinite(cfg_.damping[i]) || cfg_.damping[i] < 0.0) {
      cfg_.damping[i] = 0.0;
    }
    if (!std::isfinite(cfg_.stiffness[i]) || cfg_.stiffness[i] < 0.0) {
      cfg_.stiffness[i] = 0.0;
    }
    if (!std::isfinite(cfg_.deadband[i]) || cfg_.deadband[i] < 0.0) {
      cfg_.deadband[i] = 0.0;
    }
    if (!std::isfinite(cfg_.input_sat[i]) || cfg_.input_sat[i] <= 0.0) {
      cfg_.input_sat[i] = 1e6;
    }
    if (!std::isfinite(cfg_.ref[i])) {
      cfg_.ref[i] = 0.0;
    }
    if (!std::isfinite(cfg_.rot_mass[i]) || cfg_.rot_mass[i] <= 1e-6) {
      cfg_.rot_mass[i] = 0.1;
    }
    if (!std::isfinite(cfg_.rot_damping[i]) || cfg_.rot_damping[i] < 0.0) {
      cfg_.rot_damping[i] = 0.0;
    }
    if (!std::isfinite(cfg_.rot_stiffness[i]) || cfg_.rot_stiffness[i] < 0.0) {
      cfg_.rot_stiffness[i] = 0.0;
    }
    if (!std::isfinite(cfg_.rot_deadband[i]) || cfg_.rot_deadband[i] < 0.0) {
      cfg_.rot_deadband[i] = 0.0;
    }
    if (!std::isfinite(cfg_.rot_input_sat[i]) || cfg_.rot_input_sat[i] <= 0.0) {
      cfg_.rot_input_sat[i] = 1e6;
    }
    if (!std::isfinite(cfg_.rot_ref[i])) {
      cfg_.rot_ref[i] = 0.0;
    }
  }
  if (!std::isfinite(cfg_.max_offset_m) || cfg_.max_offset_m <= 0.0) {
    cfg_.max_offset_m = 0.02;
  }
  if (!std::isfinite(cfg_.max_rotation_rad) || cfg_.max_rotation_rad <= 0.0) {
    cfg_.max_rotation_rad = 0.05;
  }
  if (!std::isfinite(cfg_.wrench_filter_hz) || cfg_.wrench_filter_hz < 0.0) {
    cfg_.wrench_filter_hz = 0.0;
  }
  if (!std::isfinite(cfg_.max_return_speed_mps) ||
    cfg_.max_return_speed_mps <= 0.0)
  {
    cfg_.max_return_speed_mps = 0.1;
  }
  if (!std::isfinite(cfg_.max_return_angular_speed_rad_s) ||
    cfg_.max_return_angular_speed_rad_s <= 0.0)
  {
    cfg_.max_return_angular_speed_rad_s = 0.2;
  }
}

void EndEffectorAdmittance::reset()
{
  x_.fill(0.0);
  xd_.fill(0.0);
  rot_x_.fill(0.0);
  rot_xd_.fill(0.0);
  wrench_filt_.fill(0.0);
  filter_ready_ = false;
  saturated_ = false;
  trans_saturated_ = false;
  rot_saturated_ = false;
  trans_residual_.fill(0.0);
  rot_residual_w_.fill(0.0);
}

flex_teleop::Pose EndEffectorAdmittance::buildDelta() const
{
  flex_teleop::Pose delta = flex_teleop::identity();
  double R[9];
  rotMatFromRotvec(rot_x_.data(), R);
  matToPoseR(R, &delta);
  delta.m[3] = x_[0];
  delta.m[7] = x_[1];
  delta.m[11] = x_[2];
  return delta;
}

flex_teleop::Pose EndEffectorAdmittance::update(
  const double wrench6[6], double dt_s, double extra_force_deadband_n)
{
  const double dt = std::clamp(dt_s, 1e-4, 0.05);
  const double extra_db =
    (std::isfinite(extra_force_deadband_n) && extra_force_deadband_n > 0.0) ?
    extra_force_deadband_n : 0.0;
  saturated_ = false;
  trans_saturated_ = false;
  rot_saturated_ = false;
  for (int i = 0; i < 6; ++i) {
    double raw = wrench6[i];
    if (!std::isfinite(raw)) {
      raw = filter_ready_ ? wrench_filt_[i] : 0.0;
    }
    if (cfg_.wrench_filter_hz > 0.0) {
      if (!filter_ready_) {
        wrench_filt_[i] = raw;
      } else {
        const double alpha =
          1.0 - std::exp(-2.0 * kPi * cfg_.wrench_filter_hz * dt);
        wrench_filt_[i] += alpha * (raw - wrench_filt_[i]);
      }
    } else {
      wrench_filt_[i] = raw;
    }
  }
  filter_ready_ = true;

  for (int i = 0; i < 3; ++i) {
    double e = wrench_filt_[i] - cfg_.ref[i];
    const double db = cfg_.deadband[i] + extra_db;
    if (std::fabs(e) <= db) {
      e = 0.0;
    } else {
      e -= std::copysign(db, e);
    }
    e = std::clamp(e, -cfg_.input_sat[i], cfg_.input_sat[i]);

    const double xdd =
      (e - cfg_.stiffness[i] * x_[i] - cfg_.damping[i] * xd_[i]) / cfg_.mass[i];
    xd_[i] += xdd * dt;
    x_[i] += xd_[i] * dt;
    if (!std::isfinite(x_[i]) || !std::isfinite(xd_[i])) {
      x_[i] = 0.0;
      xd_[i] = 0.0;
    }
  }

  // 平动按偏移向量模长限幅（与转动及 RelativeAdmittance 一致），保证
  // constrainCommand 的退让法向 dir = x_ / ||x_|| 与饱和边界严格对齐。
  const double trans_norm = offsetNorm();
  bool trans_sat = false;
  if (trans_norm > cfg_.max_offset_m) {
    const double scale = cfg_.max_offset_m / trans_norm;
    for (int i = 0; i < 3; ++i) {
      x_[i] *= scale;
      xd_[i] = 0.0;
    }
    trans_sat = true;
  }

  for (int i = 0; i < 3; ++i) {
    if (!cfg_.rot_enabled[i]) {
      rot_x_[i] = 0.0;
      rot_xd_[i] = 0.0;
      continue;
    }
    double e = wrench_filt_[3 + i] - cfg_.rot_ref[i];
    const double db = cfg_.rot_deadband[i];
    if (std::fabs(e) <= db) {
      e = 0.0;
    } else {
      e -= std::copysign(db, e);
    }
    e = std::clamp(e, -cfg_.rot_input_sat[i], cfg_.rot_input_sat[i]);

    const double xdd =
      (e - cfg_.rot_stiffness[i] * rot_x_[i] -
      cfg_.rot_damping[i] * rot_xd_[i]) / cfg_.rot_mass[i];
    rot_xd_[i] += xdd * dt;
    rot_x_[i] += rot_xd_[i] * dt;
    if (!std::isfinite(rot_x_[i]) || !std::isfinite(rot_xd_[i])) {
      rot_x_[i] = 0.0;
      rot_xd_[i] = 0.0;
    }
  }

  // 转角按旋转向量模长限幅（与 RelativeAdmittance 一致）。
  const double rot_norm = rotationOffsetNorm();
  bool rot_sat = false;
  if (rot_norm > cfg_.max_rotation_rad) {
    const double scale = cfg_.max_rotation_rad / rot_norm;
    for (int i = 0; i < 3; ++i) {
      rot_x_[i] *= scale;
      rot_xd_[i] = 0.0;
    }
    rot_sat = true;
  }
  trans_saturated_ = trans_sat;
  rot_saturated_ = rot_sat;
  saturated_ = trans_sat || rot_sat;

  return buildDelta();
}

flex_teleop::Pose EndEffectorAdmittance::relax(double dt_s)
{
  const double dt = std::clamp(dt_s, 1e-4, 0.05);
  saturated_ = false;
  trans_saturated_ = false;
  rot_saturated_ = false;
  // 力反馈失效期间清掉滤波器就绪态，恢复后从新采样重新起滤，避免残留旧力值。
  filter_ready_ = false;
  for (int i = 0; i < 3; ++i) {
    // 无外力时的自由响应：M xdd + D xd + K x = 0，同步对速度状态 xd 限幅，
    // 防止偏移一拍回零，也避免力反馈中途恢复时 xd 残留过大速度导致突跳。
    const double xdd =
      (-cfg_.stiffness[i] * x_[i] - cfg_.damping[i] * xd_[i]) / cfg_.mass[i];
    double xd_next = xd_[i] + xdd * dt;
    xd_next = std::clamp(
      xd_next, -cfg_.max_return_speed_mps, cfg_.max_return_speed_mps);
    const double dx = xd_next * dt;

    double x_next = x_[i] + dx;
    if ((x_[i] > 0.0 && x_next < 0.0) || (x_[i] < 0.0 && x_next > 0.0)) {
      x_next = 0.0;
      xd_next = 0.0;
    } else if (std::fabs(x_next) <= 1e-6) {
      x_next = 0.0;
      xd_next = 0.0;
    }
    x_[i] = x_next;
    xd_[i] = xd_next;
    if (!std::isfinite(x_[i]) || !std::isfinite(xd_[i])) {
      x_[i] = 0.0;
      xd_[i] = 0.0;
    }
  }

  for (int i = 0; i < 3; ++i) {
    if (!cfg_.rot_enabled[i]) {
      rot_x_[i] = 0.0;
      rot_xd_[i] = 0.0;
      continue;
    }
    const double xdd =
      (-cfg_.rot_stiffness[i] * rot_x_[i] -
      cfg_.rot_damping[i] * rot_xd_[i]) / cfg_.rot_mass[i];
    double xd_next = rot_xd_[i] + xdd * dt;
    xd_next = std::clamp(
      xd_next, -cfg_.max_return_angular_speed_rad_s,
      cfg_.max_return_angular_speed_rad_s);
    const double dw = xd_next * dt;

    double x_next = rot_x_[i] + dw;
    if ((rot_x_[i] > 0.0 && x_next < 0.0) ||
      (rot_x_[i] < 0.0 && x_next > 0.0))
    {
      x_next = 0.0;
      xd_next = 0.0;
    } else if (std::fabs(x_next) <= 1e-6) {
      x_next = 0.0;
      xd_next = 0.0;
    }
    rot_x_[i] = x_next;
    rot_xd_[i] = xd_next;
    if (!std::isfinite(rot_x_[i]) || !std::isfinite(rot_xd_[i])) {
      rot_x_[i] = 0.0;
      rot_xd_[i] = 0.0;
    }
  }

  return buildDelta();
}

flex_teleop::Pose EndEffectorAdmittance::constrainCommand(
  const flex_teleop::Pose & teleop_pose,
  const flex_teleop::Pose & cmd,
  bool has_last_cmd,
  const flex_teleop::Pose & last_cmd,
  double dt_s)
{
  flex_teleop::Pose out = cmd;
  if (!has_last_cmd) {
    trans_residual_.fill(0.0);
    rot_residual_w_.fill(0.0);
    return out;
  }
  const double trans_res_norm = std::sqrt(
    trans_residual_[0] * trans_residual_[0] +
    trans_residual_[1] * trans_residual_[1] +
    trans_residual_[2] * trans_residual_[2]);
  const double rot_res_norm = std::sqrt(
    rot_residual_w_[0] * rot_residual_w_[0] +
    rot_residual_w_[1] * rot_residual_w_[1] +
    rot_residual_w_[2] * rot_residual_w_[2]);
  if (!saturated_ && trans_res_norm <= 1e-9 && rot_res_norm <= 1e-9) {
    return out;
  }

  const double dt = std::clamp(dt_s, 1e-4, 0.05);

  // 平动前向抑制与退出饱和残差衰减：
  //   - 饱和期间：以 offset 方向（末端系经 teleop_pose 旋到基坐标系）为
  //     退让方向，禁止沿 -dir 继续压入，并记录基座系残差 out.p - cmd.p；
  //   - 退出饱和 / 进入 relax() 后：仅按 max_return_speed_mps 衰减残差，
  //     主手横向/抬起运动即时透传不发粘，且退出首拍无阶跃跳变。
  const double t_norm = offsetNorm();
  if (trans_saturated_ && t_norm > 1e-9) {
    const double xl[3] = {x_[0], x_[1], x_[2]};
    double dir[3];
    for (int r = 0; r < 3; ++r) {
      dir[r] = (teleop_pose.m[r * 4 + 0] * xl[0] +
        teleop_pose.m[r * 4 + 1] * xl[1] +
        teleop_pose.m[r * 4 + 2] * xl[2]) / t_norm;
    }
    const double disp[3] = {
      out.m[3] - last_cmd.m[3],
      out.m[7] - last_cmd.m[7],
      out.m[11] - last_cmd.m[11]};
    const double press = -(disp[0] * dir[0] + disp[1] * dir[1] + disp[2] * dir[2]);
    // 当退让方向朝基座下方（如重物重力下拉）且启用防抬升锁死保护时，
    // 不冻结向上抬升分量（压桌反力 dir[2] > 0 不受影响）。
    const bool downward_pull_guard =
      cfg_.allow_upward_lift_in_saturation && (dir[2] < -0.5);
    if (press > 0.0 && !downward_pull_guard) {
      trans_residual_[0] = press * dir[0];
      trans_residual_[1] = press * dir[1];
      trans_residual_[2] = press * dir[2];
      out.m[3] += trans_residual_[0];
      out.m[7] += trans_residual_[1];
      out.m[11] += trans_residual_[2];
    } else {
      trans_residual_.fill(0.0);
    }
  } else if (trans_res_norm > 1e-9) {
    const double max_step = cfg_.max_return_speed_mps * dt;
    if (trans_res_norm <= max_step) {
      trans_residual_.fill(0.0);
    } else {
      const double scale = (trans_res_norm - max_step) / trans_res_norm;
      for (int i = 0; i < 3; ++i) {
        trans_residual_[i] *= scale;
      }
      out.m[3] += trans_residual_[0];
      out.m[7] += trans_residual_[1];
      out.m[11] += trans_residual_[2];
    }
  }

  // 转动前向抑制与退出饱和残差衰减：
  //   - 饱和期间：禁止绕 -axis_base 继续扭转，记录左乘残差旋转向量；
  //   - 退出饱和 / 进入 relax() 后：仅按 max_return_angular_speed_rad_s 衰减
  //     残差向量，主手反向松扭或其他轴旋转即时透传。
  const double r_norm = rotationOffsetNorm();
  if (rot_saturated_ && r_norm > 1e-9) {
    double R_teleop[9];
    poseRToMat(teleop_pose, R_teleop);
    const double rl[3] = {
      rot_x_[0] / r_norm, rot_x_[1] / r_norm, rot_x_[2] / r_norm};
    double axis_base[3];
    for (int r = 0; r < 3; ++r) {
      axis_base[r] = R_teleop[r * 3 + 0] * rl[0] +
        R_teleop[r * 3 + 1] * rl[1] +
        R_teleop[r * 3 + 2] * rl[2];
    }
    double R_cmd[9];
    double R_last[9];
    poseRToMat(out, R_cmd);
    poseRToMat(last_cmd, R_last);
    double R_lastT[9];
    transpose3(R_last, R_lastT);
    double R_delta[9];
    mul3(R_cmd, R_lastT, R_delta);
    double w[3];
    rotvecFromMat(R_delta, w);
    const double press = -(
      w[0] * axis_base[0] + w[1] * axis_base[1] + w[2] * axis_base[2]);
    if (press > 0.0) {
      rot_residual_w_[0] = press * axis_base[0];
      rot_residual_w_[1] = press * axis_base[1];
      rot_residual_w_[2] = press * axis_base[2];
      double R_corr[9];
      rotMatFromRotvec(rot_residual_w_.data(), R_corr);
      double R_new[9];
      mul3(R_corr, R_cmd, R_new);
      matToPoseR(R_new, &out);
    } else {
      rot_residual_w_.fill(0.0);
    }
  } else if (rot_res_norm > 1e-9) {
    const double max_angle = cfg_.max_return_angular_speed_rad_s * dt;
    if (rot_res_norm <= max_angle) {
      rot_residual_w_.fill(0.0);
    } else {
      const double scale = (rot_res_norm - max_angle) / rot_res_norm;
      for (int i = 0; i < 3; ++i) {
        rot_residual_w_[i] *= scale;
      }
      double R_cmd[9];
      poseRToMat(out, R_cmd);
      double R_res[9];
      rotMatFromRotvec(rot_residual_w_.data(), R_res);
      double R_new[9];
      mul3(R_res, R_cmd, R_new);
      matToPoseR(R_new, &out);
    }
  }
  return out;
}

double EndEffectorAdmittance::offsetNorm() const
{
  return std::sqrt(x_[0] * x_[0] + x_[1] * x_[1] + x_[2] * x_[2]);
}

double EndEffectorAdmittance::rotationOffsetNorm() const
{
  return std::sqrt(
    rot_x_[0] * rot_x_[0] + rot_x_[1] * rot_x_[1] +
    rot_x_[2] * rot_x_[2]);
}

bool EndEffectorAdmittance::hasActiveOffset() const
{
  constexpr double kEps = 1e-6;
  if (offsetNorm() > kEps || rotationOffsetNorm() > kEps) {
    return true;
  }
  const double tr = std::sqrt(
    trans_residual_[0] * trans_residual_[0] +
    trans_residual_[1] * trans_residual_[1] +
    trans_residual_[2] * trans_residual_[2]);
  const double rr = std::sqrt(
    rot_residual_w_[0] * rot_residual_w_[0] +
    rot_residual_w_[1] * rot_residual_w_[1] +
    rot_residual_w_[2] * rot_residual_w_[2]);
  return tr > kEps || rr > kEps;
}

}  // namespace flex_teleop
