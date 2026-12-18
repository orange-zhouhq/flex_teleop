// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdio>

#include "flex_teleop/pose_math.hpp"
#include "flex_teleop/payload_gravity_compensator.hpp"

namespace
{

int g_failures = 0;
int g_checks = 0;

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

constexpr double kPi = 3.14159265358979323846;

}  // namespace

int main()
{
  constexpr double kDt = 0.005;  // 200Hz
  using Comp = flex_teleop::PayloadGravityCompensator;
  const auto eye = flex_teleop::identity();

  // 1) 夹爪张开：即使存在向下力也不锁定，原样透传
  {
    Comp comp;
    const double w[6] = {0.0, 0.0, -20.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 100; ++i) {
      const auto out = comp.process(w, eye, false, kDt);
      CHECK(out.state == Comp::State::kIdle);
      CHECK_NEAR(out.wrench_ee[2], -20.0, 1e-9);
    }
    CHECK_NEAR(comp.payloadWeightN(), 0.0, 1e-12);
  }

  // 2) 压桌反力（+Z_base 向上）：夹爪闭合也不误判为重物，原样透传给导纳
  {
    Comp comp;
    const double w[6] = {0.0, 0.0, 30.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 100; ++i) {
      const auto out = comp.process(w, eye, true, kDt);
      CHECK(out.state == Comp::State::kWaiting);
      CHECK_NEAR(out.wrench_ee[2], 30.0, 1e-9);
    }
    CHECK_NEAR(comp.payloadWeightN(), 0.0, 1e-12);
  }

  // 3) 侧墙推挤（水平力大）：拒绝锁定为重物
  {
    Comp comp;
    const double w[6] = {20.0, 0.0, -10.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 100; ++i) {
      const auto out = comp.process(w, eye, true, kDt);
      CHECK(out.state == Comp::State::kWaiting);
      CHECK_NEAR(out.wrench_ee[0], 20.0, 1e-9);
    }
  }

  // 4) 快速运动期间不锁定；停稳后锁定 20N + 偏心质心 [0.1, 0, 0]m，
  //    再旋转手腕 90° 后重力与力矩仍准确扣除；放桌 +30N 接触力能准确还原
  {
    Comp comp;
    // 末端水平姿态下：f_ee = [0, 0, -20]，r_com = [0.1, 0, 0] ->
    // τ_ee = r_com × f_ee = [0, +2.0, 0]
    const double w_hold[6] = {0.0, 0.0, -20.0, 0.0, 2.0, 0.0};

    // 高速运动（0.2 m/s > 0.05 m/s）：保持 WAITING 不锁
    auto moving = eye;
    for (int i = 0; i < 60; ++i) {
      moving.m[3] += 0.2 * kDt;
      const auto out = comp.process(w_hold, moving, true, kDt);
      CHECK(out.state != Comp::State::kLocked);
    }

    // 停稳 0.25s（50 拍）锁定 + 0.20s（40 拍）斜坡升满
    Comp::Output last;
    for (int i = 0; i < 120; ++i) {
      last = comp.process(w_hold, moving, true, kDt);
    }
    CHECK(comp.state() == Comp::State::kLocked);
    CHECK_NEAR(comp.payloadWeightN(), 20.0, 1e-3);
    CHECK_NEAR(comp.comOffsetEe()[0], 0.1, 1e-3);
    CHECK_NEAR(comp.comOffsetEe()[1], 0.0, 1e-3);
    CHECK_NEAR(comp.comOffsetEe()[2], 0.0, 1e-3);
    CHECK_NEAR(comp.activeScale(), 1.0, 1e-9);
    CHECK_NEAR(last.wrench_ee[2], 0.0, 1e-3);
    CHECK_NEAR(last.wrench_ee[4], 0.0, 1e-3);
    CHECK(last.extra_force_deadband_n > 1.5);  // ~2.04 kg * 1.0 N/kg

    // 绕基座 Y 轴旋转 +90°：R = [0 0 1; 0 1 0; -1 0 0]，
    // R^T * [0, 0, -20]^T = [+20, 0, 0]；r_com=[0.1,0,0] 与 f_ee 平行 -> τ=0
    const double q_y90[4] = {0.0, std::sin(0.25 * kPi), 0.0, std::cos(0.25 * kPi)};
    const double p0[3] = {moving.m[3], 0.0, 0.0};
    const auto rot90 = flex_teleop::quaternionToPose(q_y90, p0);
    const double w_rot90[6] = {20.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const auto out_rot = comp.process(w_rot90, rot90, true, kDt);
    CHECK_NEAR(out_rot.wrench_ee[0], 0.0, 1e-3);
    CHECK_NEAR(out_rot.wrench_ee[1], 0.0, 1e-3);
    CHECK_NEAR(out_rot.wrench_ee[2], 0.0, 1e-3);
    CHECK_NEAR(out_rot.wrench_ee[4], 0.0, 1e-3);

    // 拿着 20N 重物放回桌面（桌面提供 +30N 向上反力 → 传感器实测净力 +10N）：
    // 扣除 -20N 负载重力后，输出应精确还原为 +30N 桌面接触力！
    const double w_place[6] = {0.0, 0.0, 10.0, 0.0, 2.0, 0.0};
    const auto out_place = comp.process(w_place, moving, true, kDt);
    CHECK_NEAR(out_place.wrench_ee[2], 30.0, 1e-3);

    // 松爪释放：状态立刻切 IDLE，active_scale 平滑斜坡归零（非单拍阶跃）
    const double w_zero[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const auto r1 = comp.process(w_zero, moving, false, kDt);
    CHECK(r1.state == Comp::State::kIdle);
    CHECK(r1.state_changed);
    CHECK(comp.activeScale() > 0.9);
    CHECK(comp.activeScale() < 1.0);
    for (int i = 0; i < 60; ++i) {
      comp.process(w_zero, moving, false, kDt);
    }
    CHECK_NEAR(comp.activeScale(), 0.0, 1e-9);
    CHECK_NEAR(comp.payloadWeightN(), 0.0, 1e-9);
  }

  std::printf(
    "test_payload_gravity_compensator: %d checks, %d failures\n",
    g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
