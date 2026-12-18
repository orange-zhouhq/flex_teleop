// SPDX-License-Identifier: BSD-3-Clause
//
// 文件：flex_qp_ik.cpp
//
// 每帧的装配：
//   ① H = JᵀWJ + (λ + w_post)·I ，g = −JᵀW·ẋ_des − w_post·q̇_post
//   ② box = 速度限幅 ∩ 位置限位屏障（两侧挤压时取中点）
//   ③ 可选：locked rows 等式 A·q̇ = b（m_eq）
//   ④ 解出 q̇ 后按 q ← clamp(q + q̇·dt, q_min, q_max) 积分
// 决策变量 n = 7。

#include "flex_qp_ik/flex_qp_ik.hpp"
#include "flex_qp_ik/arm_angle.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include "flex_qp_ik/proxqp_solver.hpp"
#include "flex_qp_ik/qp_assembly.hpp"
#include "flex_qp_ik/rotation_utils.hpp"

#include <chrono>

namespace flex_qp_ik
{
namespace
{

using Jacobian = Eigen::Matrix<double, 6, srs_dh_model::kArmDoF>;

/// 关节限位是否可用。SrsGeometry 允许 lower = upper = 0 表示"尚未从 URDF 写入"，
/// 这种状态下 QP 无法建 box、也无法做积分钳制，必须显式拒绝而不是静默出错。
bool limitsUsable(const srs_dh_model::SrsGeometry & g)
{
  for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
    if (!std::isfinite(g.lower[i]) || !std::isfinite(g.upper[i])) {
      return false;
    }
    if (g.lower[i] >= g.upper[i]) {
      return false;
    }
  }
  return true;
}

}  // namespace

FlexQpIk::FlexQpIk(srs_dh_model::SrsGeometry geometry, double tick_s)
: FlexQpIk(std::move(geometry), FlexQpIkOptions::forServo(tick_s))
{
}

FlexQpIk::FlexQpIk(
  srs_dh_model::SrsGeometry geometry,
  FlexQpIkOptions options)
: model_(std::move(geometry)), options_(std::move(options))
{
  if (!limitsUsable(model_.geometry())) {
    throw std::invalid_argument(
            "FlexQpIk: geometry.lower/upper 未填或存在 lower >= upper；"
            "QP IK 需要真实关节限位才能建立硬约束。");
  }


  if (options_.safety.enable_wrist_sing_barrier &&
    options_.safety.wrist_sing_index >= srs_dh_model::kArmDoF)
  {
    throw std::invalid_argument(
            "FlexQpIk: enable_wrist_sing_barrier=true 但没有设置有效的 "
            "wrist_sing_index（机器人特定，常见 7 轴球形腕为 5）。");
  }

  const int n = static_cast<int>(srs_dh_model::kArmDoF);
  H_.resize(n, n);
  g_.resize(n);
  l_box_.resize(n);
  u_box_.resize(n);

  m_eq_ = countLockedRows(row_free_);

  const auto make_configured_solver = [this]() {
      auto solver = makeQpSolver(options_.solver.qp_backend);
      // 应用 QP 内层迭代上限。
      if (auto * prox = dynamic_cast<ProxQpSolver *>(solver.get())) {
        ProxQpSolver::Settings st = prox->settings();
        st.max_iterations = std::max(1, options_.solver.qp_max_iterations);
        prox->setSettings(st);
      }
      return solver;
    };
  qp_ = make_configured_solver();
  // 硬行不可行时的退路：m_eq=0 的同尺寸求解器。只在 setLockedRows 开启
  // fallback 时被用到，但构造期就建好，避免在 200 Hz 路径里创建/分配。
  qp_soft_ = make_configured_solver();
  reinitQp();
}

void FlexQpIk::reinitQp()
{
  const int n = static_cast<int>(srs_dh_model::kArmDoF);
  qp_->init(n, m_eq_, /*m_in=*/0);
  if (qp_soft_) {
    qp_soft_->init(n, /*m_eq=*/0, /*m_in=*/0);
  }
  // 预分配复用缓冲：尺寸只随配置变化，不随帧变化。
  problem_.H.resize(n, n);
  problem_.g.resize(n);
  problem_.l_box.resize(n);
  problem_.u_box.resize(n);
  problem_.A.resize(m_eq_, n);
  problem_.b.resize(m_eq_);
  problem_.C.resize(0, 0);
  problem_.l.resize(0);
  problem_.u.resize(0);
  problem_soft_.H.resize(n, n);
  problem_soft_.g.resize(n);
  problem_soft_.l_box.resize(n);
  problem_soft_.u_box.resize(n);
  problem_soft_.A.resize(0, n);
  problem_soft_.b.resize(0);
  problem_soft_.C.resize(0, 0);
  problem_soft_.l.resize(0);
  problem_soft_.u.resize(0);
}

void FlexQpIk::setLockedRows(const std::array<double, 6> & row_free)
{
  row_free_ = row_free;
  m_eq_ = countLockedRows(row_free_);
  A_eq_.resize(m_eq_, static_cast<Eigen::Index>(srs_dh_model::kArmDoF));
  b_eq_.resize(m_eq_);
  A_eq_.setZero();
  b_eq_.setZero();
  // 尺寸变化（m_eq 变化）⇒ ProxQP 必须重新 init；这里允许丢热启动，
  // 因为该接口是配置期调用，不是每帧调用。
  reinitQp();
}

double FlexQpIk::limitMargin(const JointArray & q, int * worst_joint) const
{
  const auto & lo = model_.geometry().lower;
  const auto & up = model_.geometry().upper;
  double worst = kInf;
  int worst_i = -1;
  for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
    const double span = up[i] - lo[i];
    const double margin = std::min(q[i] - lo[i], up[i] - q[i]) / span;
    if (margin < worst) {
      worst = margin;
      worst_i = static_cast<int>(i);
    }
  }
  if (worst_joint != nullptr) {
    *worst_joint = worst_i;
  }
  return worst;
}

void FlexQpIk::buildLimitBox(
  const JointArray & q, Eigen::VectorXd & l_box, Eigen::VectorXd & u_box) const
{
  LimitBoxOptions box;
  box.qd_min = options_.safety.qd_min;
  box.qd_max = options_.safety.qd_max;
  box.barrier_gain = options_.safety.limit_barrier_gain;
  box.margin_rad = options_.safety.limit_margin_rad;
  flex_qp_ik::buildLimitBox(model_.geometry(), q, box, l_box, u_box);
}

Eigen::Matrix<double, 6, 1> FlexQpIk::computeTwist(
  const Eigen::Isometry3d & T_target, const Eigen::Isometry3d & T_cur) const
{
  Eigen::Matrix<double, 6, 1> twist;

  // 增益 = 每步消除比例 / 步长，保证 k·step = *_gain_per_step。
  const double step = std::max(options_.servo.solve_step_s, 1e-9);
  const double k_p = options_.task.pos_gain_per_step / step;
  const double k_r = options_.task.rot_gain_per_step / step;

  const Eigen::Vector3d e_p = T_target.translation() - T_cur.translation();
  twist.head<3>() = clampVectorNorm(k_p * e_p, options_.task.max_linear_vel);

  //  空间角速度约定：log(R_tgt · R_curᵀ)，与 jacobianMoveItQ 的 ω 同系。
  //   换成体坐标系形式 log(R_curᵀ · R_tgt) 不会报错，只会让收敛行为变怪。
  const Eigen::Matrix3d R_err = T_target.linear() * T_cur.linear().transpose();
  twist.tail<3>() = clampVectorNorm(
    k_r * rotationVector(R_err), options_.task.max_angular_vel);

  return twist;
}

bool FlexQpIk::solveVelocity(
  const JointArray & q, const Eigen::Matrix<double, 6, 1> & twist_des,
  JointArray & qd_out, FlexQpIkDiagnostics * diag)
{
  // 累计计数在返回前统一填，保证从任何失败路径出去都算过。
  struct TotalGuard
  {
    FlexQpIk * self;
    FlexQpIkDiagnostics * diag;
    bool hit{false};
    ~TotalGuard()
    {
      ++self->calls_total_;
      if (hit) {
        ++self->hit_cap_total_;
      }
      if (diag != nullptr) {
        diag->qp_hit_iteration_cap_total = self->hit_cap_total_;
        diag->calls_total = self->calls_total_;
      }
    }
  } guard{this, diag, false};

  if (diag != nullptr) {
    diag->locked_rows_infeasible = 0;
    diag->locked_rows_released = 0;
  }

  const Jacobian J = model_.jacobianMoveItQ(q);

  // ⓪ 一次算好 JJᵀ：自适应阻尼与零空间投影都要用
  const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();

  // ① 自适应阻尼（自适应 DLS）
  // σ_min 取 JJᵀ 最小特征值的平方根（J 是 6×7，JJᵀ 6×6，比直接对 J 做 SVD 便宜）。
  double lambda = options_.damping.damping_floor;
  if (options_.damping.enable_adaptive_damping) {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(JJt);
    const double sigma_min = std::sqrt(std::max(0.0, es.eigenvalues().minCoeff()));
    const double th = options_.damping.damping_sigma_threshold;
    if (th > 0.0 && sigma_min < th) {
      const double deficit = 1.0 - sigma_min / th;   // ∈ (0, 1]
      lambda += options_.damping.damping_span * deficit * deficit;
    }
    if (diag != nullptr) {
      diag->sigma_min = sigma_min;
    }
  }
  if (diag != nullptr) {
    diag->damping_used = lambda;
  }

  // ② 装配 H 与 g
  // H = JᵀWJ + λI + diag(w_post)，g = −JᵀW·ẋ_des − diag(w_post)·q̇_post
  //
  // (JᵀWJ)_{ij} = Σ_k J_{ki}·w_k·J_{kj}；先按行加权得到 WJ，再算 Jᵀ(WJ)。
  Jacobian WJ = J;
  for (int r = 0; r < 6; ++r) {
    WJ.row(r) *= options_.task.w_task[static_cast<std::size_t>(r)];
  }

  H_.noalias() = J.transpose() * WJ;
  H_.diagonal().array() += lambda;

  Eigen::Matrix<double, 6, 1> wtwist;
  for (int r = 0; r < 6; ++r) {
    wtwist[r] = options_.task.w_task[static_cast<std::size_t>(r)] * twist_des[r];
  }
  g_.noalias() = -(J.transpose() * wtwist);

  // ③ 零空间姿态次任务
  //  必须先投影到 J 的零空间再进 g，否则它会与主任务在同一个加权和里对抗：
  //   误差趋近 0 时主任务项 JᵀW·K·e → 0，而姿态项不随之消失，两者平衡处留下
  //   一个偏置的稳态误差（实测约 6 mm，直接把"收敛到 2 mm 容差"变成不可能）。
  //   投影后 J·(N·q̇_post) = 0，次任务对主任务一阶无干扰。
  //
  //   实现上用 N·v = v − Jᵀ(JJᵀ + λ_ns·I)⁻¹(J·v) 的形式，避免真的构造 7×7 的 N。
  // ③z 臂角零空间次任务（1 维冗余，不碰腕部）
  if (options_.arm_angle.enable_arm_angle) {
    const ArmAngleInfo aa = computeArmAngleMoveItQInfo(model_, q);
    if (diag != nullptr) {
      diag->arm_angle_psi = aa.psi;
      diag->arm_angle_conditioning = aa.conditioning;
      diag->arm_angle_degenerate = aa.status != ArmAngleStatus::kOk;
    }
    if (aa.status == ArmAngleStatus::kOk &&
        aa.conditioning >= options_.arm_angle.min_conditioning)
    {
      if (!psi_des_initialized_) {
        psi_des_ = options_.arm_angle.capture_current ?
          aa.psi : options_.arm_angle.desired_psi_rad;
        psi_des_initialized_ = true;
      }
      if (diag != nullptr) {
        diag->arm_angle_active = true;
        diag->arm_angle_desired = psi_des_;
      }
      const double err = wrapAngleRad(psi_des_ - aa.psi);
      const double qd_psi = std::clamp(
        options_.arm_angle.k_arm_angle * err,
        -options_.arm_angle.max_psi_rate_rad_s,
        options_.arm_angle.max_psi_rate_rad_s);
      const Eigen::Matrix<double, 1, srs_dh_model::kArmDoF> Jpsi =
        armAngleJacobianMoveItQ(model_, q);
      if (Jpsi.squaredNorm() > 1e-12) {
        // 先求零空间方向 v_ns = N · J_psi^T（与误差大小无关，即使 err=0 也能稳住零空间）。
        const Eigen::Matrix<double, srs_dh_model::kArmDoF, 1> jpsi_t =
          Jpsi.transpose();
        Eigen::Matrix<double, 6, 6> JJt_ns = JJt;
        JJt_ns.diagonal().array() += options_.arm_angle.nullspace_damping;
        const Eigen::Matrix<double, srs_dh_model::kArmDoF, 1> v_ns =
          jpsi_t - J.transpose() * JJt_ns.ldlt().solve(J * jpsi_t);
        const double v_ns_norm = v_ns.norm();
        if (v_ns_norm > 1e-9) {
          // 7 轴 6 维任务下零空间为 1 维单位方向 n_ns（满足 J·n_ns ≈ 0）。
          // 只沿 n_ns 加 rank-1 项 H += w·n·n^T，完全不给主任务行空间加额外阻尼。
          const Eigen::Matrix<double, srs_dh_model::kArmDoF, 1> n_ns =
            v_ns / v_ns_norm;
          const double jpsi_dot_n = (Jpsi * n_ns)(0, 0);
          double qd_ns_des =
            (jpsi_dot_n * qd_psi) / (jpsi_dot_n * jpsi_dot_n + 1e-4);
          for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
            const Eigen::Index idx = static_cast<Eigen::Index>(i);
            const double ni = n_ns[idx];
            if (std::abs(ni) > 1e-9) {
              const double lo = options_.safety.qd_min[i] / ni;
              const double hi = options_.safety.qd_max[i] / ni;
              qd_ns_des = std::clamp(
                qd_ns_des, std::min(lo, hi), std::max(lo, hi));
            }
          }
          const double w = options_.arm_angle.w_arm_angle;
          H_.noalias() += w * (n_ns * n_ns.transpose());
          g_.noalias() -= (w * qd_ns_des) * n_ns;
        }
      }
    }
  }

  // ③a 腕部奇异软势垒（R-P-R 中间轴）
  // 方向用 tanh(q/sigma)，避免 sign(q) 在 0 附近翻转导致速度不连续。
  // 这是软约束，不进硬限位。
  //
  // 取腕部中间轴（例如 7 轴球形腕 J6，index 5）：q6=0 时 J5/J7 共线，腕部丢一个自由度。
  // 旧版按 J5（index 4）实现，对奇异无效。
  if (options_.safety.enable_wrist_sing_barrier &&
      options_.safety.wrist_sing_index < srs_dh_model::kArmDoF)
  {
    const Eigen::Index js =
      static_cast<Eigen::Index>(options_.safety.wrist_sing_index);
    const double qs = q[static_cast<std::size_t>(js)];
    if (std::abs(qs) < options_.safety.wrist_sing_deadzone) {
      const double direction =
        std::tanh(qs / std::max(1e-6, options_.safety.wrist_sing_sigma));
      const double target =
        direction * (options_.safety.wrist_sing_deadzone - std::abs(qs)) * 2.0;
      H_(js, js) += options_.safety.w_wrist_sing_barrier;
      g_[js] -= options_.safety.w_wrist_sing_barrier * target;
    }
  }

  // ② box 约束
  buildLimitBox(q, l_box_, u_box_);

  // ③ 求解
  // QpProblem::validate 拒绝非有限值（inf/nan），所以"不约束"用有限大数表达。
  //
  const int n = static_cast<int>(srs_dh_model::kArmDoF);

  // ③a 硬任务行（locked rows）
  // 选中的任务行是 J_i·q̇ = twist_i 的等式，其余行走软代价。
  if (m_eq_ > 0) {
    // 固定尺寸装配 + 预分配缓冲：200 Hz 路径不 resize、不分配。
    const int n_eq = buildLockedTaskRows(
      J, twist_des, row_free_, A_locked_, b_locked_);
    A_eq_.topRows(n_eq).leftCols(n) = A_locked_.topRows(n_eq);
    b_eq_.head(n_eq) = b_locked_.head(n_eq);
  }

  // 复用同一个 QpProblem：尺寸已在 reinitQp 按配置分配好，本帧只赋值。
  problem_.H = H_;
  problem_.g = g_;
  problem_.l_box = l_box_;
  problem_.u_box = u_box_;
  if (m_eq_ > 0) {
    problem_.A = A_eq_;
    problem_.b = b_eq_;
  }

  QpResult result = qp_->solve(problem_);
  double extra_time_us = result.setup_time_us + result.solve_time_us;
  int extra_iterations = result.iterations;
  bool extra_hit_cap = result.hit_iteration_cap;
  // 硬行与 box 不可行：默认退回软行重解一次，避免持续 hold。
  // 只在 kPrimalInfeasible 触发；数值失败/迭代耗尽仍按保持处理。
  if (m_eq_ > 0 && result.status == QpStatus::kPrimalInfeasible) {
    if (diag != nullptr) {
      diag->locked_rows_infeasible = 1;
    }
    if (options_.safety.locked_rows_fallback_soft) {
      // 预分配的 soft problem：同 H/g/box，A/b 为空；无 resize/分配。
      problem_soft_.H = problem_.H;
      problem_soft_.g = problem_.g;
      problem_soft_.l_box = problem_.l_box;
      problem_soft_.u_box = problem_.u_box;
      result = qp_soft_->solve(problem_soft_);
      extra_time_us += result.setup_time_us + result.solve_time_us;
      extra_iterations += result.iterations;
      extra_hit_cap = extra_hit_cap || result.hit_iteration_cap;
      if (diag != nullptr && result.status == QpStatus::kSolved) {
        diag->locked_rows_released = 1;
      }
    }
  }

  if (diag != nullptr) {
    diag->qp_status = result.status;
    diag->qp_iterations += extra_iterations;
    diag->qp_time_us += extra_time_us;
    diag->qp_hit_iteration_cap =
      diag->qp_hit_iteration_cap || extra_hit_cap;
  }
  guard.hit = extra_hit_cap;

  if (result.status != QpStatus::kSolved) {
    // 不写 qd_out：失败时调用方保持上一拍输出。
    return false;
  }

  for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
    qd_out[i] = result.x[static_cast<Eigen::Index>(i)];
  }
  if (diag != nullptr && diag->solve_time_us <= 0.0) {
    // 速度级单次调用：整次耗时 ≈ QP 耗时（无外层迭代）。
    diag->solve_time_us = diag->qp_time_us;
  }
  return true;
}

FlexQpIkSolution FlexQpIk::solve(
  const Eigen::Isometry3d & T_target_model, const JointArray & q_hint)
{
  const auto t0 = std::chrono::steady_clock::now();
  FlexQpIkSolution out;
  out.q = q_hint;  // 失败时保持
  // 跨迭代累计：每次 solveVelocity 会累加 qp_time / qp_iterations。
  out.diag.qp_time_us = 0.0;
  out.diag.qp_iterations = 0;
  out.diag.qp_hit_iteration_cap = false;

  const auto & lo = model_.geometry().lower;
  const auto & up = model_.geometry().upper;

  // 迭代用的工作副本；起点先钳进限位。若一步都未走成，返回未改动的 q_hint。
  JointArray q = q_hint;
  for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
    q[i] = std::clamp(q[i], lo[i], up[i]);
  }
  JointArray qd{};
  bool stepped = false;

  // 遥操逻辑：目标持续运动时不能按"静止到位"提前退出——2mm 死区会让
  // 低速输出走走停停（爬行/顿挫）。只有目标确实静止（每拍位移 < 0.05mm
  // ≈ 0.01 m/s @200Hz）且误差在容差内，才跳过 QP 省算力。
  constexpr double kTargetStaticStepM = 5e-5;
  const bool target_static =
    has_last_target_ &&
    (T_target_model.translation() - last_target_.translation()).norm() <
    kTargetStaticStepM;
  last_target_ = T_target_model;
  has_last_target_ = true;

  for (int it = 0; it < std::max(1, options_.servo.max_iterations); ++it) {
    const Eigen::Isometry3d T_cur = model_.fkMoveItQ(q);
    const Eigen::Vector3d e_p = T_target_model.translation() - T_cur.translation();
    const Eigen::Matrix3d R_err =
      T_target_model.linear() * T_cur.linear().transpose();
    const double pos_err = e_p.norm();
    const double rot_err = rotationVector(R_err).norm();

    // 提前退出用固定紧判据（early_exit_*），不随速度放松，否则伺服下会
    // 变成"高速时提前停止解算、跟踪变差"。是否算"已收敛"由循环外的判据单独决定。
    const bool pose_reached =
      pos_err <= options_.servo.early_exit_pos_tol_m &&
      rot_err <= options_.servo.early_exit_rot_tol_rad;
    if (pose_reached && target_static) {
      // 仅目标静止时允许跳过 QP；记为 converged_skipped，不混入 solved/unk。
      out.q = q;
      out.diag.qp_status = QpStatus::kSolved;
      out.diag.converged_skipped = true;
      break;
    }

    const Eigen::Matrix<double, 6, 1> twist = computeTwist(T_target_model, T_cur);

    if (!solveVelocity(q, twist, qd, &out.diag)) {
      // QP 未解出可用解：停止迭代，保留已经走出来的部分进度（若一步未走则
      // 走下面的"保持"分支）。已走的每一步都过 box 约束，故中间态始终安全。
      break;
    }

    for (std::size_t i = 0; i < srs_dh_model::kArmDoF; ++i) {
      q[i] = std::clamp(q[i] + qd[i] * options_.servo.solve_step_s, lo[i], up[i]);
    }
    ++out.diag.iterations_used;
    stepped = true;
    out.q = q;
  }

  // ① 先算"到位没有"。用固定判据（converged_*）：它服务监督/故障语义、
  //    不参与控制。需要按任务速度缩放时，由调用方算好后写进这两个字段。
  {
    const Eigen::Isometry3d T_final = model_.fkMoveItQ(out.q);
    const double pos_err =
      (T_target_model.translation() - T_final.translation()).norm();
    const double rot_err = rotationVector(
      T_target_model.linear() * T_final.linear().transpose()).norm();
    out.converged = pos_err <= options_.servo.converged_pos_tol_m &&
      rot_err <= options_.servo.converged_rot_tol_rad;
  }

  // ② 再算"能不能用"。 判据是"有没有走出有效的一步"，不是"有没有到位"：
  //    伺服模式（max_iterations = 1）单帧位移被 qd_max 限幅，通常远达不到容差；
  //    若拿"到位"当可用性判据，就会每帧判失败、每帧回退，把臂冻住。
  //    （注意顺序：converged 参与 ok 的构成，故必须排在前面算。）
  out.ok = stepped || out.converged;
  // 未调用 QP 的提前退出已在循环内标记；这里不再把"未走动但 converged"
  // 一律改写成 solved，避免掩盖真实的 QP 失败（目标运动时 QP 失败仍应
  // 在诊断里显示 unk/numeric）。
  if (!out.ok) {
    out.q = q_hint;
  }

  // ③ 诊断量一律描述最终返回的 q，保证调用方读到什么就对应什么。
  const Eigen::Isometry3d T_out = model_.fkMoveItQ(out.q);
  out.diag.pos_err_m = (T_target_model.translation() - T_out.translation()).norm();
  out.diag.rot_err_rad = rotationVector(
    T_target_model.linear() * T_out.linear().transpose()).norm();
  out.diag.worst_limit_margin = limitMargin(out.q, &out.diag.worst_limit_joint);
  // 臂角诊断：即使本拍提前收敛、没有进入 solveVelocity，也要能看到 ψ。
  if (options_.arm_angle.enable_arm_angle && !out.diag.arm_angle_active) {
    const ArmAngleInfo aa = computeArmAngleMoveItQInfo(model_, out.q);
    out.diag.arm_angle_psi = aa.psi;
    out.diag.arm_angle_conditioning = aa.conditioning;
    out.diag.arm_angle_degenerate = aa.status != ArmAngleStatus::kOk;
    if (psi_des_initialized_) {
      out.diag.arm_angle_desired = psi_des_;
    }
  }
  out.diag.solve_time_us = std::chrono::duration<double, std::micro>(
    std::chrono::steady_clock::now() - t0).count();
  return out;
}

FlexQpIkSolution FlexQpIk::solveXyzRpy(
  const Eigen::Vector3d & xyz, const Eigen::Vector3d & rpy,
  const JointArray & q_hint)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = xyz;
  T.linear() = (
    Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
  return solve(T, q_hint);
}

FlexQpIkSolution FlexQpIk::solveXyzQuat(
  const Eigen::Vector3d & xyz, const Eigen::Quaterniond & quat_xyzw,
  const JointArray & q_hint)
{
  Eigen::Quaterniond q = quat_xyzw;
  if (q.norm() < 1e-12) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = xyz;
  T.linear() = q.toRotationMatrix();
  return solve(T, q_hint);
}

}  // namespace flex_qp_ik
