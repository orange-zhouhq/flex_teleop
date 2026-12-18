// SPDX-License-Identifier: Apache-2.0
#include "flex_teleop/payload_gravity_compensator.hpp"

#include <algorithm>
#include <cmath>

namespace flex_teleop
{

namespace
{

void cross3(const double a[3], const double b[3], double out[3])
{
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

double norm3(const double v[3])
{
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

}  // namespace

PayloadGravityCompensator::PayloadGravityCompensator()
: PayloadGravityCompensator(Config{})
{
}

PayloadGravityCompensator::PayloadGravityCompensator(Config cfg)
: cfg_(cfg)
{
  if (!std::isfinite(cfg_.min_payload_n) || cfg_.min_payload_n < 0.0) {
    cfg_.min_payload_n = 3.0;
  }
  if (!std::isfinite(cfg_.max_payload_n) ||
    cfg_.max_payload_n <= cfg_.min_payload_n)
  {
    cfg_.max_payload_n = std::max(80.0, cfg_.min_payload_n + 1.0);
  }
  if (!std::isfinite(cfg_.max_com_offset_m) || cfg_.max_com_offset_m < 0.0) {
    cfg_.max_com_offset_m = 0.25;
  }
  if (!std::isfinite(cfg_.max_est_speed_mps) || cfg_.max_est_speed_mps <= 0.0) {
    cfg_.max_est_speed_mps = 0.05;
  }
  if (!std::isfinite(cfg_.max_force_std_n) || cfg_.max_force_std_n <= 0.0) {
    cfg_.max_force_std_n = 2.5;
  }
  if (!std::isfinite(cfg_.max_lateral_ratio) || cfg_.max_lateral_ratio < 0.0) {
    cfg_.max_lateral_ratio = 0.35;
  }
  if (!std::isfinite(cfg_.max_lateral_tol_n) || cfg_.max_lateral_tol_n < 0.0) {
    cfg_.max_lateral_tol_n = 2.0;
  }
  if (!std::isfinite(cfg_.confirm_time_s) || cfg_.confirm_time_s <= 0.0) {
    cfg_.confirm_time_s = 0.25;
  }
  if (!std::isfinite(cfg_.ramp_time_s) || cfg_.ramp_time_s < 0.0) {
    cfg_.ramp_time_s = 0.20;
  }
  if (!std::isfinite(cfg_.inertia_deadband_per_kg) ||
    cfg_.inertia_deadband_per_kg < 0.0)
  {
    cfg_.inertia_deadband_per_kg = 1.0;
  }
  if (!std::isfinite(cfg_.gravity_mps2) || cfg_.gravity_mps2 <= 1.0) {
    cfg_.gravity_mps2 = 9.81;
  }
}

void PayloadGravityCompensator::reset()
{
  state_ = State::kIdle;
  locked_weight_n_ = 0.0;
  locked_com_ee_.fill(0.0);
  active_scale_ = 0.0;
  clearAccumulator();
  prev_pos_.fill(0.0);
  has_prev_pos_ = false;
}

void PayloadGravityCompensator::clearAccumulator()
{
  est_elapsed_s_ = 0.0;
  est_samples_ = 0;
  sum_fz_down_ = 0.0;
  sum_f_ee_.fill(0.0);
  sum_t_ee_.fill(0.0);
  ref_fz_down_ = 0.0;
}

const char * PayloadGravityCompensator::stateName(State s)
{
  switch (s) {
    case State::kIdle: return "IDLE";
    case State::kWaiting: return "WAITING";
    case State::kEstimating: return "ESTIMATING";
    case State::kLocked: return "LOCKED";
  }
  return "UNKNOWN";
}

PayloadGravityCompensator::Output PayloadGravityCompensator::process(
  const double raw_wrench_ee[6],
  const flex_teleop::Pose & ee_pose,
  bool gripper_closed,
  double dt_s)
{
  Output out;
  const double dt = std::clamp(dt_s, 1e-4, 0.05);
  const State prev_state = state_;

  for (int i = 0; i < 6; ++i) {
    out.wrench_ee[i] = std::isfinite(raw_wrench_ee[i]) ? raw_wrench_ee[i] : 0.0;
  }

  // 末端线速度估计（基座系平移差分）。
  const double pos[3] = {ee_pose.m[3], ee_pose.m[7], ee_pose.m[11]};
  double speed_mps = 0.0;
  if (has_prev_pos_) {
    const double dp[3] = {
      pos[0] - prev_pos_[0], pos[1] - prev_pos_[1], pos[2] - prev_pos_[2]};
    speed_mps = norm3(dp) / dt;
  }
  prev_pos_ = {pos[0], pos[1], pos[2]};
  has_prev_pos_ = true;

  // 将末端系力旋到基座系：f_base = R * f_ee（行主序 4x4）。
  double f_base[3]{};
  for (int r = 0; r < 3; ++r) {
    f_base[r] = ee_pose.m[r * 4 + 0] * out.wrench_ee[0] +
      ee_pose.m[r * 4 + 1] * out.wrench_ee[1] +
      ee_pose.m[r * 4 + 2] * out.wrench_ee[2];
  }
  const double fz_down = -f_base[2];  // >0 表示竖直向下拉力（重力方向）
  const double f_lat = std::sqrt(f_base[0] * f_base[0] + f_base[1] * f_base[1]);

  if (!gripper_closed) {
    // 夹爪张开：回到 IDLE，停止辨识，补偿系数平滑归零。
    state_ = State::kIdle;
    clearAccumulator();
  } else {
    if (state_ == State::kIdle) {
      state_ = State::kWaiting;
      clearAccumulator();
    }

    if (state_ == State::kWaiting || state_ == State::kEstimating) {
      // 准静态纯向下重力判定：
      //   1) 竖直向下力在 [min_payload_n, max_payload_n] 内（排除压桌 +Z 反力）；
      //   2) 水平力占比小（排除侧墙推挤/斜向刮擦）；
      //   3) 末端近似静止（排除快速加减速惯性力）。
      const bool gravity_like =
        (fz_down >= cfg_.min_payload_n) &&
        (fz_down <= cfg_.max_payload_n) &&
        (f_lat <= cfg_.max_lateral_ratio * fz_down + cfg_.max_lateral_tol_n) &&
        (speed_mps <= cfg_.max_est_speed_mps);

      if (!gravity_like) {
        state_ = State::kWaiting;
        clearAccumulator();
      } else {
        if (state_ == State::kWaiting) {
          state_ = State::kEstimating;
          clearAccumulator();
          ref_fz_down_ = fz_down;
        }
        // 力跳变超过阈值则重置窗口，避免把接触过渡态平均进去。
        if (std::fabs(fz_down - ref_fz_down_) > cfg_.max_force_std_n) {
          clearAccumulator();
          ref_fz_down_ = fz_down;
        }
        est_elapsed_s_ += dt;
        ++est_samples_;
        sum_fz_down_ += fz_down;
        for (int i = 0; i < 3; ++i) {
          sum_f_ee_[i] += out.wrench_ee[i];
          sum_t_ee_[i] += out.wrench_ee[3 + i];
        }

        if (est_elapsed_s_ >= cfg_.confirm_time_s && est_samples_ > 0) {
          const double inv_n = 1.0 / static_cast<double>(est_samples_);
          locked_weight_n_ = std::clamp(
            sum_fz_down_ * inv_n, cfg_.min_payload_n, cfg_.max_payload_n);

          // 最小范数质心估计：r_com = (f_ee × τ_ee) / ||f_ee||²，
          // 使得 r_com × f_ee 精确重现垂直于 f_ee 的重力矩分量。
          const double f_avg[3] = {
            sum_f_ee_[0] * inv_n, sum_f_ee_[1] * inv_n, sum_f_ee_[2] * inv_n};
          const double t_avg[3] = {
            sum_t_ee_[0] * inv_n, sum_t_ee_[1] * inv_n, sum_t_ee_[2] * inv_n};
          const double f_sq =
            f_avg[0] * f_avg[0] + f_avg[1] * f_avg[1] + f_avg[2] * f_avg[2];
          if (f_sq > 1e-6) {
            double r_com[3];
            cross3(f_avg, t_avg, r_com);
            for (int i = 0; i < 3; ++i) {
              r_com[i] /= f_sq;
            }
            const double r_norm = norm3(r_com);
            if (r_norm > cfg_.max_com_offset_m && r_norm > 1e-9) {
              const double s = cfg_.max_com_offset_m / r_norm;
              for (int i = 0; i < 3; ++i) {
                r_com[i] *= s;
              }
            }
            locked_com_ee_ = {r_com[0], r_com[1], r_com[2]};
          } else {
            locked_com_ee_.fill(0.0);
          }
          state_ = State::kLocked;
          clearAccumulator();
        }
      }
    }
  }

  // 补偿系数斜坡：kLocked → 1.0；其他状态（尤其松爪 kIdle）→ 0.0。
  const double target_scale = (state_ == State::kLocked) ? 1.0 : 0.0;
  if (cfg_.ramp_time_s <= 1e-6) {
    active_scale_ = target_scale;
  } else {
    const double step = dt / cfg_.ramp_time_s;
    if (active_scale_ < target_scale) {
      active_scale_ = std::min(target_scale, active_scale_ + step);
    } else if (active_scale_ > target_scale) {
      active_scale_ = std::max(target_scale, active_scale_ - step);
    }
  }
  if (state_ == State::kIdle && active_scale_ <= 1e-9) {
    locked_weight_n_ = 0.0;
    locked_com_ee_.fill(0.0);
  }

  // 按当前末端姿态实时计算末端系负载重力与重力矩并扣除：
  //   f_load_ee = R^T · [0, 0, -W]^T = -W · [R20, R21, R22]^T
  //   τ_load_ee = r_com_ee × f_load_ee
  if (active_scale_ > 1e-9 && locked_weight_n_ > 0.0) {
    const double eff_w = active_scale_ * locked_weight_n_;
    const double f_load_ee[3] = {
      -eff_w * ee_pose.m[8],
      -eff_w * ee_pose.m[9],
      -eff_w * ee_pose.m[10]};
    double t_load_ee[3];
    cross3(locked_com_ee_.data(), f_load_ee, t_load_ee);
    for (int i = 0; i < 3; ++i) {
      out.gravity_ee[i] = f_load_ee[i];
      out.gravity_ee[3 + i] = t_load_ee[i];
      out.wrench_ee[i] -= f_load_ee[i];
      out.wrench_ee[3 + i] -= t_load_ee[i];
    }
    out.extra_force_deadband_n =
      active_scale_ * (locked_weight_n_ / cfg_.gravity_mps2) *
      cfg_.inertia_deadband_per_kg;
  }

  out.state = state_;
  out.state_changed = (state_ != prev_state);
  return out;
}

}  // namespace flex_teleop
