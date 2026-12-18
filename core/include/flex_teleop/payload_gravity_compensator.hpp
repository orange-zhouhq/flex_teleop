// SPDX-License-Identifier: Apache-2.0
//
// 在线负载重力补偿器（独立核心模块，无 ROS 依赖、稳态 0 堆分配）：
//   用于单臂末端导纳前置，区分“夹持未知重物”与“碰桌/环境接触”。
//
// 物理模型（基座系重力 + 末端系质心偏置）：
//   - 负载重力在基座系恒竖直向下：f_base = [0, 0, -W]^T（W = m·g >= 0）；
//   - 旋到末端系：f_ee = R^T · f_base（R 为基座→末端旋转矩阵）；
//   - 末端系重力矩：τ_ee = r_com_ee × f_ee；
//   - 输出去重后外力：W_out = W_in - scale · [f_ee; τ_ee]。
//
// 状态机（便于日志排查）：
//   kIdle       : 夹爪张开，无负载；若此前有锁定负载，scale 平滑归零；
//   kWaiting    : 夹爪闭合，等待准静态纯向下重力窗口（排除压桌 +Z 和侧向接触）；
//   kEstimating : 满足准静态条件，累积平均 W 与 r_com_ee，持续 confirm_time_s；
//   kLocked     : 锁定负载重量与质心偏置，scale 平滑升至 1.0，任意旋转姿态实时扣除。
//
#pragma once

#include <array>
#include <cstdint>

#include "flex_teleop/types.hpp"

namespace flex_teleop
{

class PayloadGravityCompensator
{
public:
  enum class State : std::uint8_t
  {
    kIdle = 0,
    kWaiting = 1,
    kEstimating = 2,
    kLocked = 3,
  };

  struct Config
  {
    /// 判定为“存在重物”的最小竖直向下力（N，基座系 -Z）。
    double min_payload_n{3.0};
    /// 允许锁定的最大负载重力上限（N，防止异常力值被当成重物）。
    double max_payload_n{80.0};
    /// 允许锁定的最大质心偏置模长（m，末端系，防止异常力矩放大）。
    double max_com_offset_m{0.25};
    /// 辨识窗口内允许的最大末端线速度（m/s）。
    double max_est_speed_mps{0.05};
    /// 辨识窗口内允许的最大力变化幅值（N，相对窗口均值）。
    double max_force_std_n{2.5};
    /// 辨识窗口内允许的水平力占比：sqrt(fx^2+fy^2) <= ratio*|fz| + tol。
    double max_lateral_ratio{0.35};
    double max_lateral_tol_n{2.0};
    /// 连续满足准静态条件多少秒后锁定负载（s）。
    double confirm_time_s{0.25};
    /// 锁定接入 / 松爪释放时的补偿系数斜坡时长（s），防止阶跃。
    double ramp_time_s{0.20};
    /// 按估计质量动态附加的平动死区系数（N/kg），抑制搬运重物加减速惯性力。
    double inertia_deadband_per_kg{1.0};
    /// 重力加速度（m/s²），用于计算 mass_kg。
    double gravity_mps2{9.81};
  };

  struct Output
  {
    std::array<double, 6> wrench_ee{};     ///< 扣除负载重力后的末端系 6D 力/力矩
    std::array<double, 6> gravity_ee{};    ///< 本拍扣除的负载重力分量（便于排查）
    double extra_force_deadband_n{0.0};    ///< 建议附加的平动死区（抗搬运惯性）
    State state{State::kIdle};
    bool state_changed{false};
  };

  PayloadGravityCompensator();
  explicit PayloadGravityCompensator(Config cfg);

  /// 硬复位（激活/停用/会话切换/关闭模块）：立即清空估计与斜坡状态。
  void reset();

  /// 每拍处理：
  ///   raw_wrench_ee : 末端系 6D 外力（force[0..2], torque[3..5]）
  ///   ee_pose       : 基座→末端位姿（仅用 R 与平移差分估速）
  ///   gripper_closed: 夹爪是否处于闭合持物态（由调用方带迟滞判定）
  ///   dt_s          : 本拍时长
  Output process(
    const double raw_wrench_ee[6],
    const flex_teleop::Pose & ee_pose,
    bool gripper_closed,
    double dt_s);

  State state() const {return state_;}
  double payloadWeightN() const {return locked_weight_n_;}
  double payloadMassKg() const {return locked_weight_n_ / cfg_.gravity_mps2;}
  const std::array<double, 3> & comOffsetEe() const {return locked_com_ee_;}
  double activeScale() const {return active_scale_;}

  static const char * stateName(State s);

private:
  void clearAccumulator();

  Config cfg_;
  State state_{State::kIdle};

  // 已锁定的负载参数（基座系向下重力大小 W >= 0，末端系质心偏置 r_com_ee）。
  double locked_weight_n_{0.0};
  std::array<double, 3> locked_com_ee_{};
  double active_scale_{0.0};

  // 辨识窗口累积量（固定标量，0 堆分配）。
  double est_elapsed_s_{0.0};
  int est_samples_{0};
  double sum_fz_down_{0.0};
  std::array<double, 3> sum_f_ee_{};
  std::array<double, 3> sum_t_ee_{};
  double ref_fz_down_{0.0};

  // 末端位置差分估速。
  std::array<double, 3> prev_pos_{};
  bool has_prev_pos_{false};
};

}  // namespace flex_teleop
