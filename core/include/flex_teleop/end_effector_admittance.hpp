// SPDX-License-Identifier: Apache-2.0
//
// 单臂末端导纳（力/力矩偏移式）：
//   e_f = sat(deadband(LPF(W_force) - F_ref))
//   e_t = sat(deadband(LPF(W_torque) - T_ref))
//   M_f xdd_f + D_f xd_f + K_f x_f = e_f
//   M_t xdd_t + D_t xd_t + K_t x_t = e_t
// 输出末端系 6D 小位姿 ΔT（平移 + 按轴可选的转动），调用方右乘到遥操目标：
//   T_cmd = T_teleop · ΔT
//
// 与 RelativeAdmittance 的区别：作用于单臂遥操目标（偏移式），状态以
// 遥操目标为 nominal；接触力/力矩驱动目标退让，消失后收敛回零。
//
// 面向压桌等准静态接触的补充语义：
//   - update() 输入力/力矩先经过一阶低通（wrench_filter_hz，0 关闭）；
//   - relax() 在力反馈失效/侧 invalid 时按 M/D/K 自然衰减且限速回零，
//     不允许像 reset() 那样一拍阶跃回零；
//   - constrainCommand() 在偏移/转角饱和时冻结沿受力（矩）推进方向的
//     目标前进分量，避免继续压入/扭转导致力（矩）冲保护。
//
#pragma once

#include <array>

#include "flex_teleop/types.hpp"

namespace flex_teleop
{

class EndEffectorAdmittance
{
public:
  struct Config
  {
    // 平动导纳
    std::array<double, 3> mass{2.0, 2.0, 2.0};        // kg
    // ζ≈0.7：D = 2*0.7*sqrt(M*K) = 2*0.7*sqrt(2*800) ≈ 56 N·s/m。
    std::array<double, 3> damping{56.0, 56.0, 56.0};  // N s/m
    // 默认柔和档：K * max_offset = 800 * 0.05 = 40N（压桌/贴合）。
    std::array<double, 3> stiffness{800.0, 800.0, 800.0};  // N/m
    std::array<double, 3> deadband{2.0, 2.0, 2.0};    // N
    std::array<double, 3> input_sat{120.0, 120.0, 120.0};  // N
    std::array<double, 3> ref{0.0, 0.0, 0.0};         // N
    double max_offset_m{0.05};

    // 转动导纳（P1，按轴可选；轴序 = 旋转向量 (x,y,z) 即末端系
    // roll/pitch/yaw 轴）。默认启用 x/y（pitch/roll 找平），关闭 z（yaw）。
    // ζ≈1.0（临界阻尼）：D = 2*sqrt(M*K) = 2*sqrt(0.1*5) ≈ 1.41 N·m·s/rad。
    std::array<double, 3> rot_mass{0.1, 0.1, 0.1};           // kg·m²
    std::array<double, 3> rot_damping{1.4, 1.4, 1.4};        // N·m·s/rad
    std::array<double, 3> rot_stiffness{5.0, 5.0, 5.0};      // N·m/rad
    std::array<double, 3> rot_deadband{0.3, 0.3, 0.3};      // N·m
    std::array<double, 3> rot_input_sat{5.0, 5.0, 5.0};     // N·m
    std::array<double, 3> rot_ref{0.0, 0.0, 0.0};           // N·m
    std::array<bool, 3> rot_enabled{true, true, false};     // x, y, z
    double max_rotation_rad{0.05};

    /// 输入力/力矩一阶低通截止频率（Hz）；<=0 关闭滤波。
    double wrench_filter_hz{25.0};
    /// 力反馈失效（wrench 超时 / 侧 invalid）时 relax 的最大回零速度。
    double max_return_speed_mps{0.1};
    /// 同上，转动的最大回零角速度（rad/s）。
    double max_return_angular_speed_rad_s{0.2};
    /// 饱和前向抑制保护：当平动退让方向明显指向基座下方（dir.z < -0.5，
    /// 如拎重物尚未完成负载去重时的重力下拉）时，不冻结向上抬升分量。
    /// 压桌场景桌面反力朝上（dir.z > 0），不受此开关影响。
    bool allow_upward_lift_in_saturation{true};
  };

  EndEffectorAdmittance();
  explicit EndEffectorAdmittance(Config cfg);

  /// 硬复位（激活/停用/会话切换）：清零状态与滤波器。
  void reset();

  /// wrench 为末端系 6D（force[0..2]，torque[3..5]）。
  /// dt_s 为本拍时长；extra_force_deadband_n 为按负载质量附加的平动死区（N）。
  /// 返回末端系小位姿 ΔT（平移 + 启用的转动轴）。
  flex_teleop::Pose update(
    const double wrench6[6], double dt_s, double extra_force_deadband_n = 0.0);

  /// 力反馈失效/侧无效时的平滑泄放：M·ẍ + D·ẋ + K·x = 0（平动与转动），
  /// 并按 max_return_*_speed 限速回零；返回 ΔT。
  flex_teleop::Pose relax(double dt_s);

  /// 饱和时的前向抑制及退出饱和时的残差限速恢复：
  ///   - 平动饱和时：以 offset 方向（末端系，经 teleop_pose 旋到基坐标系）为
  ///     退让方向，禁止 cmd 相对 last_cmd 继续压入该反方向，并记录基座系残差；
  ///   - 转动饱和时：以转角向量方向为退让轴，禁止继续绕受力矩反方向扭转，并记录残差；
  ///   - 退出饱和或进入 relax() 后：仅将残差按 max_return_*_speed 限速衰减回 0，
  ///     主手横向/抬起等新运动即时透传不发粘，同时消除退出饱和时的单拍阶跃。
  /// has_last_cmd=false 时清零残差并直接返回 cmd。
  flex_teleop::Pose constrainCommand(
    const flex_teleop::Pose & teleop_pose,
    const flex_teleop::Pose & cmd,
    bool has_last_cmd,
    const flex_teleop::Pose & last_cmd,
    double dt_s = 0.005);

  double offsetNorm() const;
  double rotationOffsetNorm() const;
  /// 当前是否存在非零导纳偏移或退出饱和残差（用于 joint 模式按需切入 IK）。
  bool hasActiveOffset() const;
  bool saturated() const {return saturated_;}
  bool rotationSaturated() const {return rot_saturated_;}
  const std::array<double, 3> & offset() const {return x_;}
  const std::array<double, 3> & rotationOffset() const {return rot_x_;}

private:
  flex_teleop::Pose buildDelta() const;

  Config cfg_;
  std::array<double, 3> x_{};
  std::array<double, 3> xd_{};
  std::array<double, 3> rot_x_{};
  std::array<double, 3> rot_xd_{};
  // 0..2 = force 滤波值；3..5 = torque 滤波值。
  std::array<double, 6> wrench_filt_{};
  bool filter_ready_{false};
  bool saturated_{false};
  bool trans_saturated_{false};
  bool rot_saturated_{false};
  // 饱和前向抑制在基座系累积的位置/旋转残差（out = res ∘ raw_cmd）；
  // 退出饱和/relax 后仅衰减该残差，不粘住主手横向/抬起运动。
  std::array<double, 3> trans_residual_{};
  std::array<double, 3> rot_residual_w_{};
};

}  // namespace flex_teleop
