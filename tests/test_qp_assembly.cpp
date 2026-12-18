// SPDX-License-Identifier: Apache-2.0
//
// QP 装配层与失败语义测试。
//
// 覆盖三件曾经"看起来对、其实错"的事：
//   1. 限位 box 的方向（靠近下限必须给出正下界 = 强制朝外）；
//   2. 硬任务行（locked rows）的 A/b 装配与 ProxQP 可行性判定；
//   3. 腕部奇异势垒必须作用在 J6（index 5），不是 J5。
//
// 只依赖 Eigen + flex_qp_ik + srs_dh_model，不依赖 ROS / yaml / 模型包。
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>

#include "flex_qp_ik/flex_qp_ik.hpp"
#include "flex_qp_ik/proxqp_solver.hpp"
#include "flex_qp_ik/qp_assembly.hpp"
#include "srs_dh_model/srs_dh_model.hpp"

namespace
{

int g_checks = 0;
int g_failures = 0;

#define CHECK(cond)                                                      \
  do {                                                                   \
    ++g_checks;                                                          \
    if (!(cond)) {                                                       \
      std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
      ++g_failures;                                                      \
    }                                                                    \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                            \
  do {                                                                   \
    ++g_checks;                                                          \
    const double _a = (a), _b = (b);                                     \
    if (std::fabs(_a - _b) > (tol)) {                                    \
      std::printf("  FAIL %s:%d  |%.9f - %.9f| > %g\n", __FILE__,        \
                  __LINE__, _a, _b, static_cast<double>(tol));           \
      ++g_failures;                                                      \
    }                                                                    \
  } while (0)

using flex_qp_ik::JointArray;

/// 通用 S-R-S 7 轴构型（常见量级，不对应任何特定产品）。
srs_dh_model::SrsGeometry genericSrs()
{
  srs_dh_model::SrsGeometry g{};
  const double alpha[7] = {
    -1.5707963267948966, 1.5707963267948966, -1.5707963267948966,
    1.5707963267948966, -1.5707963267948966, 1.5707963267948966, 0.0};
  const double d[7] = {0.30, 0.0, 0.30, 0.0, 0.20, 0.0, 0.10};
  for (int i = 0; i < 7; ++i) {
    g.a[i] = 0.0;
    g.alpha[i] = alpha[i];
    g.d[i] = d[i];
    g.mapping.q_sign[i] = 1.0;
    g.mapping.q_offset[i] = 0.0;
  }
  const double lo[7] = {-2.90, -1.80, -2.80, -1.80, -2.90, -1.20, -2.50};
  const double up[7] = {2.90, 1.80, 2.80, 1.80, 2.90, 1.20, 2.50};
  for (int i = 0; i < 7; ++i) {
    g.lower[i] = lo[i];
    g.upper[i] = up[i];
  }
  g.T_tc_link_dh_base = Eigen::Isometry3d::Identity();
  g.T_dh_flange_link7 = Eigen::Isometry3d::Identity();
  return g;
}

void testLimitBox()
{
  const auto g = genericSrs();
  flex_qp_ik::LimitBoxOptions opt;
  opt.qd_min.fill(-2.0);
  opt.qd_max.fill(2.0);
  opt.barrier_gain = 2.0;
  opt.margin_rad = 0.02;

  // 各关节的限位中点：此时离两侧都远，box 应完全等于速度限幅。
  const JointArray center{-0.1, 0.675, -1.4, 0.5125, 0.0, 0.0, 0.0};
  Eigen::VectorXd l(7), u(7);
  flex_qp_ik::buildLimitBox(g, center, opt, l, u);
  for (int i = 0; i < 7; ++i) {
    CHECK_NEAR(l[i], -2.0, 1e-12);
    CHECK_NEAR(u[i], 2.0, 1e-12);
  }

  // 靠近下限：下界必须变正（强制朝外），而不是继续允许往下走。
  JointArray near_lo = center;
  near_lo[0] = g.lower[0] + 0.01;
  flex_qp_ik::buildLimitBox(g, near_lo, opt, l, u);
  CHECK_NEAR(l[0], 0.02, 1e-12);

  // 靠近上限：上界必须变负。
  JointArray near_up = center;
  near_up[0] = g.upper[0] - 0.01;
  flex_qp_ik::buildLimitBox(g, near_up, opt, l, u);
  CHECK_NEAR(u[0], -0.02, 1e-12);

  // 速度限幅仍然生效。
  opt.qd_max[0] = 0.5;
  flex_qp_ik::buildLimitBox(g, center, opt, l, u);
  CHECK_NEAR(u[0], 0.5, 1e-12);

  // 两侧屏障矛盾（区间宽度 < 2ε）→ 取中点，保证 QP 有可行域。
  auto narrow = g;
  narrow.lower[6] = -0.01;
  narrow.upper[6] = 0.01;
  JointArray qn = center;
  qn[6] = 0.0;
  flex_qp_ik::buildLimitBox(narrow, qn, opt, l, u);
  CHECK_NEAR(l[6], 0.0, 1e-12);
  CHECK_NEAR(u[6], 0.0, 1e-12);
}

void testLockedRowsAssembly()
{
  Eigen::Matrix<double, 6, 7> J = Eigen::Matrix<double, 6, 7>::Zero();
  for (int i = 0; i < 6; ++i) {
    J(i, i) = 1.0 + 0.1 * i;
    J(i, 6) = 0.5 - 0.05 * i;
  }
  Eigen::Matrix<double, 6, 1> twist;
  twist << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;

  const std::array<double, 6> row_free{1.0, 1.0, 1.0, 0.0, 0.2, 1.0};
  Eigen::Matrix<double, 6, 7> A;
  Eigen::Matrix<double, 6, 1> b;
  const int n = flex_qp_ik::buildLockedTaskRows(J, twist, row_free, A, b);
  CHECK(n == 2);
  CHECK_NEAR(b[0], 4.0, 1e-12);
  CHECK_NEAR(b[1], 5.0, 1e-12);
  for (int c = 0; c < 7; ++c) {
    CHECK_NEAR(A(0, c), J(3, c), 1e-12);
    CHECK_NEAR(A(1, c), J(4, c), 1e-12);
  }

  const std::array<double, 6> all_free{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  CHECK(flex_qp_ik::countLockedRows(all_free) == 0);
  CHECK(flex_qp_ik::buildLockedTaskRows(J, twist, all_free, A, b) == 0);
}

void testBoxQpWithLockedRows()
{
  flex_qp_ik::ProxQpSolver qp;
  qp.init(7, /*m_eq=*/2, /*m_in=*/0);

  flex_qp_ik::QpProblem problem;
  problem.H = Eigen::MatrixXd::Identity(7, 7);
  problem.g = Eigen::VectorXd::Zero(7);
  problem.l_box = Eigen::VectorXd::Constant(7, -1.0);
  problem.u_box = Eigen::VectorXd::Constant(7, 1.0);

  Eigen::MatrixXd A(2, 7);
  A.setZero();
  A(0, 3) = 1.0;
  A(1, 4) = 1.0;
  problem.A = A;
  problem.b.resize(2);
  problem.b << 0.1, -0.2;

  const flex_qp_ik::QpResult r = qp.solve(problem);
  CHECK(r.status == flex_qp_ik::QpStatus::kSolved);
  CHECK_NEAR(r.x[3], 0.1, 1e-6);
  CHECK_NEAR(r.x[4], -0.2, 1e-6);
  CHECK_NEAR(r.x[0], 0.0, 1e-6);

  // 等式与 box 冲突 → 不得返回 kSolved（安全语义：不得使用该解）。
  problem.A = Eigen::MatrixXd::Zero(1, 7);
  problem.A(0, 0) = 1.0;
  problem.b.resize(1);
  problem.b << 2.0;
  qp.reset();
  qp.init(7, 1, 0);
  const flex_qp_ik::QpResult bad = qp.solve(problem);
  CHECK(bad.status != flex_qp_ik::QpStatus::kSolved);
}

void testWristBarrierIsJ6()
{
  // 库默认必须是"关闭 + 索引未配置"：J6=index 5 是具体机型的模型知识，
  // 不能藏在通用库里。
  const flex_qp_ik::FlexQpIkOptions defaults;
  CHECK(!defaults.safety.enable_wrist_sing_barrier);
  CHECK(defaults.safety.wrist_sing_index == flex_qp_ik::kAutoJointIndex);
  CHECK_NEAR(defaults.safety.wrist_sing_deadzone, 0.26, 1e-12);

  const auto g = genericSrs();
  flex_qp_ik::FlexQpIkOptions opt = flex_qp_ik::FlexQpIkOptions::forServo(5e-3);
  opt.safety.enable_wrist_sing_barrier = true;
  opt.safety.wrist_sing_index = 5;   // 7 轴球形腕中间腕轴: J6

  // 开了但没给索引必须构造期报错，不能静默不生效。
  {
    flex_qp_ik::FlexQpIkOptions bad = opt;
    bad.safety.wrist_sing_index = flex_qp_ik::kAutoJointIndex;
    bool threw = false;
    try {
      flex_qp_ik::FlexQpIk bad_ik(g, bad);
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    CHECK(threw);
  }

  flex_qp_ik::FlexQpIk ik(g, opt);

  const Eigen::Matrix<double, 6, 1> zero =
    Eigen::Matrix<double, 6, 1>::Zero();

  // q6 > 0：势垒必须给正速度；q6 < 0：负速度。
  for (double q6 : {0.05, -0.05}) {
    JointArray q{0.1, 0.6, -1.0, 0.3, 0.6, q6, 0.0};
    JointArray qd{};
    CHECK(ik.solveVelocity(q, zero, qd));
    CHECK(qd[5] * q6 > 0.0);
    CHECK(std::fabs(qd[5]) > 1e-4);
  }

  // 反例：q5 靠近 0、q6=0.4（势垒 deadzone 外）→ 不应有 q5 偏置。
  // 这条正是旧版把势垒错放到 J5 时会失败的测试。
  JointArray q{0.1, 0.6, -1.0, 0.3, 0.02, 0.4, 0.0};
  JointArray qd{};
  CHECK(ik.solveVelocity(q, zero, qd));
  CHECK(std::fabs(qd[4]) < 1e-9);
  CHECK(std::fabs(qd[5]) < 1e-9);
}


void testFlexLockedRowsIntegration()
{
  // setLockedRows 必须真的把 QP 的 m_eq 改成硬等式（而不是只存了掩码）。
  const auto g = genericSrs();
  flex_qp_ik::FlexQpIkOptions opt = flex_qp_ik::FlexQpIkOptions::forServo(5e-3);
  opt.safety.enable_wrist_sing_barrier = false;
  flex_qp_ik::FlexQpIk ik(g, opt);
  ik.setLockedRows({1.0, 1.0, 1.0, 0.0, 0.0, 0.0});

  const JointArray q{0.1, 0.6, -1.0, 0.3, 0.6, 0.4, 0.0};
  Eigen::Matrix<double, 6, 1> twist;
  twist << 0.01, -0.02, 0.0, 0.1, -0.1, 0.05;

  JointArray qd{};
  CHECK(ik.solveVelocity(q, twist, qd));
  const Eigen::Matrix<double, 6, 7> J = ik.model().jacobianMoveItQ(q);
  const Eigen::Map<const Eigen::Matrix<double, 7, 1>> qdm(qd.data());
  const Eigen::Vector3d w = J.block<3, 7>(3, 0) * qdm;
  CHECK((w - twist.tail<3>()).norm() < 1e-4);
}


void testConstructorAndDefaults()
{
  const auto g = genericSrs();
  flex_qp_ik::FlexQpIk a(g);
  flex_qp_ik::FlexQpIkOptions opt = flex_qp_ik::FlexQpIkOptions::forServo(5e-3);
  flex_qp_ik::FlexQpIk b(g, opt);

  // 裸默认值必须就是 200 Hz 伺服口径，不能是 one-shot。
  const flex_qp_ik::FlexQpIkOptions defaults;
  CHECK(defaults.servo.max_iterations == 1);
  CHECK_NEAR(defaults.servo.solve_step_s, 5e-3, 1e-15);
  CHECK_NEAR(a.options().servo.solve_step_s, 5e-3, 1e-15);
  CHECK(a.options().servo.max_iterations == 1);
}

void testLockedRowsFallback()
{
  const auto g = genericSrs();
  flex_qp_ik::FlexQpIkOptions opt = flex_qp_ik::FlexQpIkOptions::forServo(5e-3);
  opt.safety.enable_wrist_sing_barrier = false;
  flex_qp_ik::FlexQpIk ik(g, opt);
  const JointArray q{0.1, 0.6, -1.0, 0.3, 0.6, 0.4, 0.0};

  Eigen::Matrix<double, 6, 1> infeasible;
  infeasible.setZero();
  infeasible[0] = 100.0;   // 硬行要求 vx=100 m/s，box ±4.5 rad/s 不可能满足

  // 默认 fallback：硬行不可行时退回软行重解，不能每帧 hold 把臂冻住。
  ik.setLockedRows({0.0, 1.0, 1.0, 1.0, 1.0, 1.0});
  JointArray qd{};
  flex_qp_ik::FlexQpIkDiagnostics diag;
  CHECK(ik.solveVelocity(q, infeasible, qd, &diag));
  CHECK(diag.locked_rows_infeasible == 1);
  CHECK(diag.locked_rows_released == 1);
  for (double v : qd) {
    CHECK(std::fabs(v) <= 4.5 + 1e-9);
  }

  // 严格模式：保持硬语义，返回 false（调用方据 false 走保持）。
  flex_qp_ik::FlexQpIkOptions strict_opt = opt;
  strict_opt.safety.locked_rows_fallback_soft = false;
  flex_qp_ik::FlexQpIk strict(g, strict_opt);
  strict.setLockedRows({0.0, 1.0, 1.0, 1.0, 1.0, 1.0});
  JointArray qd_strict{};
  flex_qp_ik::FlexQpIkDiagnostics diag_strict;
  CHECK(!strict.solveVelocity(q, infeasible, qd_strict, &diag_strict));
  CHECK(diag_strict.locked_rows_infeasible == 1);
  CHECK(diag_strict.locked_rows_released == 0);
}

}  // namespace

int main()
{
  std::printf("[limit box]\n");
  testLimitBox();
  std::printf("[locked rows assembly]\n");
  testLockedRowsAssembly();
  std::printf("[box QP + locked rows]\n");
  testBoxQpWithLockedRows();
  std::printf("[wrist singularity barrier on J6]\n");
  testWristBarrierIsJ6();
  std::printf("[FlexQpIk locked rows integration]\n");
  testFlexLockedRowsIntegration();
  std::printf("[constructor overload + defaults]\n");
  testConstructorAndDefaults();
  std::printf("[locked rows infeasible fallback]\n");
  testLockedRowsFallback();

  std::printf("\ntest_qp_assembly: %d checks, %d failures\n",
              g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
