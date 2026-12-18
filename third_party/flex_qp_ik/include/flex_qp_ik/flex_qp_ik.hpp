// SPDX-License-Identifier: BSD-3-Clause
//
// 速度级 7 轴 QP IK。
//
// 每拍：位姿误差 -> 期望 twist -> QP -> qd；调用方按 q += qd*dt 积分。
// 决策变量 q̇（n=7）：
//
//   min  ½‖J q̇ − ẋ_des‖²_W + ½λ‖q̇‖² + ½w_post‖q̇ − q̇_post‖²
//   s.t. l_box ≤ q̇ ≤ u_box
//        A q̇ = b          （可选硬任务行 / locked rows）
//
// H = JᵀWJ + λI + w_post·I，g = −JᵀW ẋ_des − w_post·q̇_post。
// box = 速度限幅 ∩ 位置限位屏障：
//   l_box_i = max(q̇_min_i, −k_lim·(q_i − q_min_i − ε))
//   u_box_i = min(q̇_max_i, +k_lim·(q_max_i − ε − q_i))

#ifndef FLEX_QP_IK__FLEX_QP_IK_HPP_
#define FLEX_QP_IK__FLEX_QP_IK_HPP_

#include <array>
#include <limits>
#include <memory>
#include <string>

#include <Eigen/Geometry>

#include "srs_dh_model/srs_dh_model.hpp"
#include "flex_qp_ik/qp_solver.hpp"
#include "flex_qp_ik/types.hpp"

namespace flex_qp_ik
{

inline constexpr double kInf = std::numeric_limits<double>::infinity();

/// 求解选项。默认值面向 200 Hz 伺服回路（单帧小步、连续、贴限位即刹车）。
struct TaskOptions
{
  /// 每步消除误差的比例；内部增益 = *_gain_per_step / servo.solve_step_s。
  /// 0.5 = 每步消掉一半，1~2 步收敛且不过冲；>1 会振荡。
  double pos_gain_per_step{0.5};
  double rot_gain_per_step{0.5};
  /// 期望 twist 的模长护栏（不是速度限制；真正的限制是 safety.qd_*）。
  double max_linear_vel{3.0};
  double max_angular_vel{8.0};
  /// 任务空间选择矩阵，行序 [vx vy vz | wx wy wz]；0 = 该自由度不做位置控制。
  std::array<double, 6> w_task{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
};

struct DampingOptions
{
  /// 自适应 DLS：σ < σ_th 时 λ = λ_floor + λ_span·(1 − σ_min/σ_th)²。
  bool enable_adaptive_damping{true};
  double damping_floor{1e-4};
  double damping_span{1e-2};
  double damping_sigma_threshold{0.05};
};


/// 臂角（肘摆角）零空间次任务。
/// 只约束 7 轴冗余的 1 维臂角，不再使用固定 7 维关节偏好。
struct ArmAngleOptions
{
  bool enable_arm_angle{false};
  /// 首次有效求解时是否把当前臂角作为参考；true=随接入构型自适应。
  bool capture_current{true};
  /// capture_current=false 时使用的固定参考臂角 [rad]。
  double desired_psi_rad{0.0};
  /// 朝参考臂角的增益 [1/s]。
  double k_arm_angle{1.0};
  /// 零空间任务权重。
  double w_arm_angle{0.05};
  /// 臂角可观测性下限（两肘平面法向夹角的 sin）；低于此值不介入。
  double min_conditioning{0.087};
  /// 零空间投影阻尼。
  double nullspace_damping{1e-6};
  /// 参考臂角变化速度上限 [rad/s]。
  double max_psi_rate_rad_s{0.5};
};

/// 安全层配置：关节限位屏障、腕部奇异势垒、速度 box、locked rows 策略。
///  机器人特定项（wrist_sing_index）必须由适配层显式设置。
struct SafetyOptions
{
  /// 腕部奇异软势垒（R-P-R 中间轴，常见 7 轴球形腕为 J6 / index 5）；默认关闭。
  /// 开启但索引未配置会在构造时抛异常。
  bool enable_wrist_sing_barrier{false};
  std::size_t wrist_sing_index{kAutoJointIndex};
  double wrist_sing_deadzone{0.26};
  double w_wrist_sing_barrier{0.3};
  double wrist_sing_sigma{0.05};
  /// 关节限位速度级屏障：进入 ε 带后最多用 k·(距离) rad/s 靠近限位。
  double limit_barrier_gain{2.0};
  double limit_margin_rad{0.02};
  /// 关节速度 box；应直接取上层真正能下发的速度，让 IK 与下发同速。
  JointArray qd_max{2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0};
  JointArray qd_min{-2.0, -2.0, -2.0, -2.0, -2.0, -2.0, -2.0};
  /// locked rows 与 box 不可行时是否自动退回软行重解（默认 true：硬行不可行时退回软行）。
  ///  这是安全网，不是稳态：持续不可行意味着每帧 2× QP。调用方应按
  ///   `locked_rows_released` 的连续帧数做降级（连续 N 帧后配置期改成全软），
  ///   而不是长期依赖 fallback。
  bool locked_rows_fallback_soft{true};
};

struct ServoOptions
{
  /// 单次 solve() 内的最大 QP 迭代次数；伺服固定 1（每拍一次 QP + 一步积分）。
  int max_iterations{1};
  /// 积分步长 [s]；伺服下等于控制周期（200 Hz → 5e-3）。
  double solve_step_s{5e-3};
  /// 迭代提前退出判据（固定紧值，不随速度放松）。
  double early_exit_pos_tol_m{2e-3};
  double early_exit_rot_tol_rad{2e-3};
  /// converged 汇报判据；需要按任务速度缩放时由调用方算好再写进来。
  double converged_pos_tol_m{2e-3};
  double converged_rot_tol_rad{2e-3};
};

struct SolverOptions
{
  /// QP 后端名。见 availableQpBackends()。
  std::string qp_backend{"proxqp"};
  /// QP 内层迭代上限，实时界的唯一硬来源（见原注释的指令数实测）。
  int qp_max_iterations{30};
};

/// 速度级 QP IK 的完整配置。按职责分组，不再把 59 个标量平铺。
struct FlexQpIkOptions
{
  TaskOptions task;
  DampingOptions damping;
  ArmAngleOptions arm_angle;
  SafetyOptions safety;
  ServoOptions servo;
  SolverOptions solver;

  /// 伺服形态：每帧一次 QP + 一步积分，跨帧累加收敛。
  static FlexQpIkOptions forServo(double tick_s)
  {
    FlexQpIkOptions o;
    o.servo.max_iterations = 1;
    o.servo.solve_step_s = tick_s;
    return o;
  }
};

/// 诊断输出（成功失败均填写）。
struct FlexQpIkDiagnostics
{
  QpStatus qp_status{QpStatus::kUnknown};
  /// 本拍因"目标静止且已收敛"跳过 QP（不是失败，也不是真正求解成功）。
  bool converged_skipped{false};
  int qp_iterations{0};
  double qp_time_us{0.0};
  /// 最终 FK 复核的位姿残差（不是 QP 内部量，而是"解到底把末端送到了哪里"）。
  double pos_err_m{kInf};
  double rot_err_rad{kInf};
  /// 归一化限位余量：0 = 贴限位，0.5 = 量程正中，<0 = 越限。
  double worst_limit_margin{std::numeric_limits<double>::quiet_NaN()};
  /// worst_limit_margin 对应的关节索引（0-based；-1 = 无有效数据）。
  int worst_limit_joint{-1};
  int iterations_used{0};

  // 臂角零空间任务诊断（仅 enable_arm_angle 时填写）。
  /// 当前 q 的臂角 ψ（MoveIt q 约定）。
  double arm_angle_psi{0.0};
  /// 本会话捕获/设定的参考 ψ。
  double arm_angle_desired{0.0};
  /// ψ 可观测性 [0,1]；低于 min_conditioning 时任务不介入。
  double arm_angle_conditioning{0.0};
  /// 本拍 ψ 次任务是否真正进入 QP。
  bool arm_angle_active{false};
  /// 几何退化，ψ 为回退量（wrap(θ3)），不是真臂角。
  bool arm_angle_degenerate{false};

  // 自适应阻尼的诊断（用于确认它在奇异位形真的介入过）
  /// 本次 solveVelocity 实际使用的阻尼 λ。
  double damping_used{0.0};
  /// 本次 solveVelocity 用到的 J 最小奇异值。接近 0 说明处于奇异附近。
  double sigma_min{0.0};

  /// 整次位姿级 `solve()` 墙钟耗时 [μs]（含 FK/装配/全部 QP 迭代）。
  /// 速度级 `solveVelocity` 单次调用时等于当次 `qp_time_us`。
  double solve_time_us{0.0};

  // 实时性诊断
  /// 本次调用的 QP 是否撞上内层迭代上限（= 算力不够没算完，不是无解）。
  ///
  /// 撞上限会让该帧走"保持"。伺服下这是安全的（本帧返回 false，调用方保持），
  /// 但它是"控制频率被打断"的直接信号，所以必须能被统计。
  /// 上实机验证 2 ms 实时界时，看这个计数比看耗时更能说明问题。
  bool qp_hit_iteration_cap{false};
  /// 自构造以来累计撞上限的次数与总调用次数。用比值判断实时性裕量：
  ///   - 比值为 0 → 迭代上限（默认 30）对当前工况绰绰有余
  ///   - 比值升高 → 工况变难或上限偏紧，需调 `qp_max_iterations` 或降低目标速度
  long qp_hit_iteration_cap_total{0};
  long calls_total{0};

  /// 硬行本次返回 kPrimalInfeasible（硬行与 box 冲突的显式信号）。
  int locked_rows_infeasible{0};
  /// fallback 软行重解成功（1 = 本帧已放开硬行且拿到可用解）。
  ///  infeasible=1 且 released=0 表示"尝试释放但软解也失败"，调用方应 hold，
  ///   不能理解成"锁已释放、可以继续"。
  int locked_rows_released{0};

};

/// 位姿级求解结果。
///
///  `ok` 与 `converged` 含义不同：
///   - `ok`        = 本次产出了一个可用的关节角。伺服模式下这就是"本帧可以走
///                   这一步"，不代表已经到达目标。
///   - `converged` = 已经落到 position/rotation_tolerance 之内（真的到位了）。
///
/// 两者不能混用：伺服每帧只走一步，单帧位移被 qd_max 限幅，通常到不了
/// 2 mm 容差；用 converged 当可用性判据会每帧回退到 q_hint。
struct FlexQpIkSolution
{
  /// 是否产出了可用的 q（QP 至少成功走了一步，或已收敛）。
  bool ok{false};
  /// 是否已收敛到容差内。
  bool converged{false};
  /// `ok = false` 时等于输入的 q_hint，即保持语义（保持上一拍输出）。
  /// `ok = true` 但 `converged = false` 时是本帧走到的中间位（已受限位与步长约束）。
  JointArray q{};
  FlexQpIkDiagnostics diag{};
};

/// 速度级 QP 逆运动学求解器。纯 C++，无 ROS 依赖，可在 200 Hz 回路内同步调用。
///
/// 使用约定：
///   - 实例串行复用（内部 QP 热启动），不要跨线程共享；
///   - 关节限位从 geometry.lower/upper 读，构造时必须已填好（否则抛异常）。
class FlexQpIk
{
public:
  /// 伺服构造（推荐）：等价于 `FlexQpIkOptions::forServo(tick_s)`。
  ///
  /// @param geometry   S-R-S DH 几何，必须已填 lower/upper
  /// @param tick_s     控制周期（200 Hz → 5e-3）
  /// @throws std::invalid_argument 限位未填或 lower >= upper
  FlexQpIk(srs_dh_model::SrsGeometry geometry, double tick_s = 5e-3);

  /// 按完整选项构造。需要细调参数时才用；否则请用上面的伺服构造。
  /// @throws std::invalid_argument 限位未填或 lower >= upper
  explicit FlexQpIk(
    srs_dh_model::SrsGeometry geometry,
    FlexQpIkOptions options);

  const srs_dh_model::SrsDhModel & model() const { return model_; }
  const FlexQpIkOptions & options() const { return options_; }
  const JointArray & lower() const { return model_.geometry().lower; }
  const JointArray & upper() const { return model_.geometry().upper; }
  /// 当前硬任务行掩码（< 0.5 = 硬等式）。
  const std::array<double, 6> & lockedRows() const { return row_free_; }

  /// 速度级入口：给定当前 q 与模型系期望 twist，解 QP 得 q̇。
  ///
  /// @param q            当前关节角（MoveIt 约定）
  /// @param twist_des    期望末端 twist，[v(0:3); ω(3:6)]，模型系，ω 为空间角速度
  /// @param qd_out       解出的关节速度 [rad/s]
  /// @param diag         可选诊断输出
  /// @return false = 无可用解（不可行 / 迭代耗尽 / 数值失败），
  ///         此时 qd_out 未写入，调用方保持上一拍输出。
  bool solveVelocity(
    const JointArray & q,
    const Eigen::Matrix<double, 6, 1> & twist_des,
    JointArray & qd_out,
    FlexQpIkDiagnostics * diag = nullptr);

  /// 位姿级入口：内部迭代 max_iterations 次，每次 位姿误差 -> twist -> QP -> 积分。
  /// 目标位姿在模型系（通常为 tc_link 下的 link7）。
  FlexQpIkSolution solve(
    const Eigen::Isometry3d & T_target_model,
    const JointArray & q_hint);

  /// 直观入口：位置 + RPY（ZYX，与 ROS `setRPY` 一致）→ 关节角。
  /// 内部转到 Isometry 再走 `solve()`；结果里的 `diag.solve_time_us` 含转换开销。
  FlexQpIkSolution solveXyzRpy(
    const Eigen::Vector3d & xyz,
    const Eigen::Vector3d & rpy,
    const JointArray & q_hint);

  /// 直观入口：位置 + 四元数 xyzw（ROS 约定）→ 关节角。
  FlexQpIkSolution solveXyzQuat(
    const Eigen::Vector3d & xyz,
    const Eigen::Quaterniond & quat_xyzw,
    const JointArray & q_hint);

  /// 运行期更新四个容差；不重建 QP，保留热启动。
  /// 约束 converged_* >= early_exit_*；违反时返回 false 且不修改。
  bool setTolerances(double early_pos, double early_rot, double conv_pos, double conv_rot);

  /// 清除臂角参考；下一次有效求解重新按 capture_current 捕获。
  void resetArmAngleReference() { psi_des_initialized_ = false; }

  /// 清除目标运动参考（新会话/源切换时调用，避免跨会话误判静止）。
  void resetTargetReference() { has_last_target_ = false; }

  /// 设置硬任务行：row_free[i] < 0.5 表示 J_i·q̇ = twist_i，其余行走软代价。
  /// 会重建 QP（m_eq 变化），不可每帧调用。
  /// 不可行时由 SafetyOptions::locked_rows_fallback_soft 决定退回软行或返回失败。
  void setLockedRows(const std::array<double, 6> & row_free);

  /// 归一化限位余量：min_i( min(q_i−lo_i, up_i−q_i) / (up_i−lo_i) )。
  double limitMargin(const JointArray & q, int * worst_joint = nullptr) const;

private:
  /// 组装 box 约束：速度限幅 ∩ 位置限位屏障。两侧挤压时取中点以保证可行性。
  void buildLimitBox(
    const JointArray & q, Eigen::VectorXd & l_box, Eigen::VectorXd & u_box) const;

  /// 由当前位姿与目标位姿算期望 twist（模型系，含增益与限幅）。
  Eigen::Matrix<double, 6, 1> computeTwist(
    const Eigen::Isometry3d & T_target, const Eigen::Isometry3d & T_cur) const;

  /// 按 m_eq_ 重建 QP。locked rows 变化时调用。
  void reinitQp();

  srs_dh_model::SrsDhModel model_;
  FlexQpIkOptions options_;
  /// 硬任务行掩码：< 0.5 为硬等式。默认全软。
  std::array<double, 6> row_free_{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  int m_eq_{0};
  Eigen::MatrixXd A_eq_{};
  Eigen::VectorXd b_eq_{};
  /// 固定尺寸装配缓冲：200 Hz 路径不 resize、不分配。
  Eigen::Matrix<double, 6, srs_dh_model::kArmDoF> A_locked_{};
  Eigen::Matrix<double, 6, 1> b_locked_{};
  /// 复用同一 QpProblem，避免每帧给 H/g/A 重新分配。
  QpProblem problem_{};
  /// fallback 专用的预分配 problem（A/b 为空）。
  QpProblem problem_soft_{};
  /// 硬行不可行时的退路求解器（m_eq=0，其余尺寸与 qp_ 一致）。
  std::unique_ptr<QpSolver> qp_soft_;
  bool psi_des_initialized_{false};
  double psi_des_{0.0};
  /// 上一拍目标位姿：用于区分"目标静止保持"与"目标持续运动"。
  /// 仅目标静止且已收敛时才允许跳过 QP；运动目标每拍都走一步。
  Eigen::Isometry3d last_target_{Eigen::Isometry3d::Identity()};
  bool has_last_target_{false};
  /// 求解器临时量：复用缓冲，避免 200 Hz 下每帧堆分配。
  Eigen::MatrixXd H_{};
  Eigen::VectorXd g_{};
  Eigen::VectorXd l_box_{};
  Eigen::VectorXd u_box_{};

  std::unique_ptr<QpSolver> qp_;

  /// 实时性累计计数（供 TotalGuard 递增）。
  long calls_total_{0};
  long hit_cap_total_{0};

  friend struct TotalGuard;
};

}  // namespace flex_qp_ik

#endif  // FLEX_QP_IK__FLEX_QP_IK_HPP_
