// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstdio>

#include "flex_teleop/pose_math.hpp"
#include "flex_teleop/end_effector_admittance.hpp"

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

void force(double fx, double fy, double fz, double w[6])
{
  for (int i = 0; i < 6; ++i) {
    w[i] = 0.0;
  }
  w[0] = fx;
  w[1] = fy;
  w[2] = fz;
}

void torque(double tx, double ty, double tz, double w[6])
{
  for (int i = 0; i < 6; ++i) {
    w[i] = 0.0;
  }
  w[3] = tx;
  w[4] = ty;
  w[5] = tz;
}

}  // namespace

int main()
{
  constexpr double kDt = 0.005;  // 200Hz

  // 1) 零力：输出单位阵
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 0.0, w);
    const auto delta = adm.update(w, kDt);
    CHECK_NEAR(delta.m[3], 0.0, 1e-12);
    CHECK_NEAR(delta.m[7], 0.0, 1e-12);
    CHECK_NEAR(delta.m[11], 0.0, 1e-12);
    CHECK_NEAR(delta.m[0], 1.0, 1e-12);
  }

  // 2) 死区内力（1N < 2N）：不动作
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 1.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK_NEAR(adm.offset()[2], 0.0, 1e-12);
  }

  // 3) 持续 +z 外力（20N）：目标沿 +z 退让，且不超过 5cm 限幅
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 20.0, w);
    for (int i = 0; i < 400; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offset()[2] > 0.0);
    CHECK(std::fabs(adm.offset()[2]) <= 0.05 + 1e-9);
    CHECK_NEAR(adm.offset()[0], 0.0, 1e-12);
  }

  // 3b) 大力输入：退让仍被 max_offset 限幅在 5cm 内且标记饱和
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 100.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offset()[2] > 0.048);
    CHECK(adm.offset()[2] <= 0.05 + 1e-9);
    CHECK(adm.saturated());
  }

  // 4) 输入饱和：1000N 时输出有限且被限幅
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(1000.0, 0.0, 0.0, w);
    for (int i = 0; i < 2000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(std::isfinite(adm.offset()[0]));
    CHECK(std::fabs(adm.offset()[0]) <= 0.05 + 1e-9);
    CHECK(adm.saturated());
  }

  // 5) 负方向：-x 外力 → 偏移 -x
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(-20.0, 0.0, 0.0, w);
    for (int i = 0; i < 100; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offset()[0] < 0.0);
  }

  // 6) 力撤销后收敛回零
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 20.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offsetNorm() > 0.0);
    force(0.0, 0.0, 0.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offsetNorm() < 1e-3);
  }

  // 7) reset 立即归零
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 20.0, w);
    for (int i = 0; i < 100; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offsetNorm() > 0.0);
    adm.reset();
    CHECK_NEAR(adm.offsetNorm(), 0.0, 1e-12);
    CHECK(!adm.saturated());
  }

  // 8) relax：偏移按限速平滑回零，不能一拍阶跃
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 50.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    const double before = adm.offsetNorm();
    CHECK(before > 0.048);
    const double max_step = 0.1 * kDt;  // 默认 max_return_speed_mps=0.1
    const auto d1 = adm.relax(kDt);
    const double after1 = adm.offsetNorm();
    CHECK(after1 < before);
    CHECK(before - after1 <= max_step + 1e-9);
    CHECK(after1 > 0.04);  // 仍保留大部分偏移，而非一拍清零
    CHECK_NEAR(d1.m[11], after1, 1e-9);

    bool monotonic = true;
    for (int i = 0; i < 500; ++i) {
      const double a = adm.offsetNorm();
      adm.relax(kDt);
      const double b = adm.offsetNorm();
      if (b > a + 1e-12) {
        monotonic = false;
      }
    }
    CHECK(monotonic);
    CHECK(adm.offsetNorm() < 1e-6);
  }

  // 9) 力输入一阶低通：阶跃力下短期响应小于关闭滤波
  {
    flex_teleop::EndEffectorAdmittance::Config cfg;
    cfg.wrench_filter_hz = 25.0;
    flex_teleop::EndEffectorAdmittance filtered(cfg);
    flex_teleop::EndEffectorAdmittance::Config raw_cfg;
    raw_cfg.wrench_filter_hz = 0.0;
    flex_teleop::EndEffectorAdmittance raw(raw_cfg);
    double w0[6];
    force(0.0, 0.0, 0.0, w0);
    double w1[6];
    force(0.0, 0.0, 20.0, w1);
    filtered.update(w0, kDt);
    raw.update(w0, kDt);
    for (int i = 0; i < 20; ++i) {
      filtered.update(w1, kDt);
      raw.update(w1, kDt);
    }
    CHECK(filtered.offset()[2] > 0.0);
    CHECK(filtered.offset()[2] < raw.offset()[2]);
  }

  // 10) 饱和前向抑制：沿受力方向继续压入被冻结，横向/后退保留
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 600.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    const auto teleop_pose = flex_teleop::identity();
    auto last_cmd = flex_teleop::identity();
    auto deeper = flex_teleop::identity();
    deeper.m[3] = 0.01;    // 横向 +x 1cm
    deeper.m[11] = -0.01;  // 沿受力反方向（-z）继续压入 1cm
    const auto limited =
      adm.constrainCommand(teleop_pose, deeper, true, last_cmd);
    CHECK_NEAR(limited.m[3], 0.01, 1e-9);  // 横向不受限
    CHECK_NEAR(limited.m[11], 0.0, 1e-9);  // 压入分量被冻结
    auto back = flex_teleop::identity();
    back.m[11] = 0.01;  // 后退（+z）正常允许
    const auto allowed = adm.constrainCommand(teleop_pose, back, true, last_cmd);
    CHECK_NEAR(allowed.m[11], 0.01, 1e-9);
    const auto first =
      adm.constrainCommand(teleop_pose, deeper, false, last_cmd);
    CHECK_NEAR(first.m[11], -0.01, 1e-9);  // 无 last_cmd 不抑制
  }

  // 11) 力矩死区（0.2 N·m < 0.3 N·m）：不产生转动偏移
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    torque(0.2, 0.0, 0.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK_NEAR(adm.rotationOffsetNorm(), 0.0, 1e-12);
  }

  // 12) +x 力矩 → 绕末端 x 轴转动；ΔT 旋转矩阵与旋转向量一致
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    torque(0.5, 0.0, 0.0, w);
    flex_teleop::Pose delta = flex_teleop::identity();
    for (int i = 0; i < 200; ++i) {
      delta = adm.update(w, kDt);
    }
    const double theta = adm.rotationOffset()[0];
    CHECK(theta > 0.03);
    CHECK(adm.rotationOffsetNorm() <= 0.05 + 1e-9);
    CHECK_NEAR(adm.rotationOffset()[1], 0.0, 1e-12);
    CHECK_NEAR(adm.rotationOffset()[2], 0.0, 1e-12);
    // 行主序 R：m[5]=R11=cosθ, m[6]=R12=-sinθ, m[9]=R21=sinθ
    CHECK_NEAR(delta.m[5], std::cos(theta), 1e-6);
    CHECK_NEAR(delta.m[6], -std::sin(theta), 1e-6);
    CHECK_NEAR(delta.m[9], std::sin(theta), 1e-6);
  }

  // 13) 默认关闭 yaw（z 轴）；显式开启后 τz 产生转动
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    torque(0.0, 0.0, 2.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK_NEAR(adm.rotationOffset()[2], 0.0, 1e-12);

    flex_teleop::EndEffectorAdmittance::Config cfg;
    cfg.rot_enabled[2] = true;
    flex_teleop::EndEffectorAdmittance adm_yaw(cfg);
    for (int i = 0; i < 200; ++i) {
      adm_yaw.update(w, kDt);
    }
    CHECK(adm_yaw.rotationOffset()[2] > 0.045);
  }

  // 14) 转角限幅：饱和标志置位，模长 ≤ max_rotation_rad
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    torque(5.0, 0.0, 0.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.rotationOffsetNorm() <= 0.05 + 1e-9);
    CHECK(adm.rotationOffsetNorm() > 0.048);
    CHECK(adm.rotationSaturated());
    CHECK(adm.saturated());
  }

  // 15) relax 同时平滑泄放转动：限速、不阶跃、最终归零
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    torque(5.0, 0.0, 0.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.rotationSaturated());
    const double before = adm.rotationOffsetNorm();
    const double max_step = 0.2 * kDt;  // 默认 max_return_angular_speed=0.2
    const auto d = adm.relax(kDt);
    const double after = adm.rotationOffsetNorm();
    CHECK(after < before);
    CHECK(before - after <= max_step + 1e-9);
    CHECK(after > 0.03);
    CHECK(d.m[5] < 1.0);  // ΔT 含旋转
    for (int i = 0; i < 500; ++i) {
      adm.relax(kDt);
    }
    CHECK(adm.rotationOffsetNorm() < 1e-6);
    CHECK(adm.offsetNorm() < 1e-6);
  }

  // 16) 饱和平动抑制：teleop 姿态旋转 90°(绕 y) 时，末端 +z 映射到基座 +x
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 600.0, w);
    for (int i = 0; i < 200; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    const double q[4] = {0.0, std::sin(0.25 * 3.14159265358979323846),
      0.0, std::cos(0.25 * 3.14159265358979323846)};
    const double p0[3] = {0.0, 0.0, 0.0};
    const auto teleop_pose = flex_teleop::quaternionToPose(q, p0);
    const auto last_cmd = teleop_pose;
    auto deeper = teleop_pose;
    deeper.m[3] = -0.01;   // 沿基座 -x（= -退让方向）继续压入
    deeper.m[7] = 0.01;    // 基座 +y 横向移动
    const auto limited =
      adm.constrainCommand(teleop_pose, deeper, true, last_cmd);
    CHECK_NEAR(limited.m[3], 0.0, 1e-6);
    CHECK_NEAR(limited.m[7], 0.01, 1e-9);
  }

  // 17) 饱和转动抑制：绕退让轴反方向继续扭转被冻结，正向/反向松扭允许
  {
    flex_teleop::EndEffectorAdmittance::Config cfg;
    cfg.rot_enabled[2] = true;
    flex_teleop::EndEffectorAdmittance adm(cfg);
    double w[6];
    torque(0.0, 0.0, 5.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.rotationSaturated());
    const auto teleop_pose = flex_teleop::identity();
    const auto last_cmd = flex_teleop::identity();
    const double p0[3] = {0.0, 0.0, 0.0};
    const double q_press[4] = {
      0.0, 0.0, std::sin(-0.005), std::cos(-0.005)};
    const auto pressing = flex_teleop::quaternionToPose(q_press, p0);
    const auto limited =
      adm.constrainCommand(teleop_pose, pressing, true, last_cmd);
    CHECK(flex_teleop::rotationAngle(teleop_pose, limited) < 1e-6);
    const double q_back[4] = {
      0.0, 0.0, std::sin(0.005), std::cos(0.005)};
    const auto backing = flex_teleop::quaternionToPose(q_back, p0);
    const auto allowed =
      adm.constrainCommand(teleop_pose, backing, true, last_cmd);
    CHECK_NEAR(flex_teleop::rotationAngle(teleop_pose, allowed), 0.01, 1e-3);
  }

  // 18) 退出饱和平滑追回（含 wrench 超时进入 relax()）：不得单拍阶跃跳变
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 100.0, w);
    flex_teleop::Pose delta = flex_teleop::identity();
    for (int i = 0; i < 1000; ++i) {
      delta = adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    // 饱和后主手继续下压 10cm，输出被冻结在 z=0。
    auto teleop_pose = flex_teleop::identity();
    teleop_pose.m[11] = -0.15;
    auto last_cmd = flex_teleop::identity();  // z=0
    auto cmd = flex_teleop::poseMultiply(teleop_pose, delta);  // z=-0.10
    last_cmd = adm.constrainCommand(teleop_pose, cmd, true, last_cmd, kDt);
    CHECK_NEAR(last_cmd.m[11], 0.0, 1e-9);

    // 突然力反馈超时进入 relax()：saturated() 立刻变 false，delta 与残差
    // 各自按 max_return_speed_mps=0.1m/s 限速衰减（合速度 ≤ 0.2m/s），
    // 禁止单拍跳 10cm。
    const double max_step = 2.0 * 0.1 * kDt;
    for (int i = 0; i < 400; ++i) {
      delta = adm.relax(kDt);
      CHECK(!adm.saturated());
      cmd = flex_teleop::poseMultiply(teleop_pose, delta);
      const auto next = adm.constrainCommand(
        teleop_pose, cmd, true, last_cmd, kDt);
      const double step = std::fabs(next.m[11] - last_cmd.m[11]);
      CHECK(step <= max_step + 1e-9);
      last_cmd = next;
    }
    // 最终应平滑追上 teleop_pose（delta 已回零）。
    CHECK_NEAR(last_cmd.m[11], -0.15, 1e-3);
  }

  // 19) 转动退出饱和平滑追回：禁止单拍角度阶跃
  {
    flex_teleop::EndEffectorAdmittance::Config cfg;
    cfg.rot_enabled[2] = true;
    flex_teleop::EndEffectorAdmittance adm(cfg);
    double w[6];
    torque(0.0, 0.0, 5.0, w);
    flex_teleop::Pose delta = flex_teleop::identity();
    for (int i = 0; i < 1000; ++i) {
      delta = adm.update(w, kDt);
    }
    CHECK(adm.rotationSaturated());
    const double p0[3] = {0.0, 0.0, 0.0};
    const double q_deep[4] = {0.0, 0.0, std::sin(-0.15), std::cos(-0.15)};
    const auto teleop_pose = flex_teleop::quaternionToPose(q_deep, p0);
    auto last_cmd = flex_teleop::identity();
    auto cmd = flex_teleop::poseMultiply(teleop_pose, delta);
    last_cmd = adm.constrainCommand(teleop_pose, cmd, true, last_cmd, kDt);
    CHECK(flex_teleop::rotationAngle(flex_teleop::identity(), last_cmd) < 1e-6);

    const double max_ang = 2.0 * 0.2 * kDt;  // delta + 残差各自 ≤ 0.2 rad/s
    for (int i = 0; i < 400; ++i) {
      delta = adm.relax(kDt);
      cmd = flex_teleop::poseMultiply(teleop_pose, delta);
      const auto next = adm.constrainCommand(
        teleop_pose, cmd, true, last_cmd, kDt);
      const double step = flex_teleop::rotationAngle(last_cmd, next);
      CHECK(step <= max_ang + 1e-5);
      last_cmd = next;
    }
    CHECK(flex_teleop::rotationAngle(teleop_pose, last_cmd) < 1e-2);
  }

  // 20) relax() 中途恢复力反馈：速度状态已同步限幅，恢复首拍无突跳
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 100.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    for (int i = 0; i < 20; ++i) {
      adm.relax(kDt);
    }
    const double before = adm.offset()[2];
    force(0.0, 0.0, 0.0, w);
    adm.update(w, kDt);
    const double after = adm.offset()[2];
    // 未限幅时 xd 会积攒到 ~-0.71m/s（单步 > 3.5mm）；限幅后首步应 < 1mm。
    CHECK(std::fabs(before - after) < 0.001);
  }

  // 21) 多轴平动按模长限幅：斜向大力下 ||x|| ≤ max_offset_m
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(100.0, 100.0, 100.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.offsetNorm() <= 0.05 + 1e-9);
    CHECK(adm.saturated());
  }

  // 22) 退出饱和残差衰减期间：横向运动即时透传（不发粘），短时断档恢复无跳变
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    force(0.0, 0.0, 100.0, w);
    flex_teleop::Pose delta = flex_teleop::identity();
    for (int i = 0; i < 1000; ++i) {
      delta = adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    auto teleop_pose = flex_teleop::identity();
    teleop_pose.m[11] = -0.15;
    auto last_cmd = flex_teleop::identity();
    auto cmd = flex_teleop::poseMultiply(teleop_pose, delta);
    last_cmd = adm.constrainCommand(teleop_pose, cmd, true, last_cmd, kDt);
    CHECK_NEAR(last_cmd.m[11], 0.0, 1e-9);

    // 模拟 50ms（10 拍）短时断档：只跑 relax()、保留 last_cmd 基准。
    for (int i = 0; i < 10; ++i) {
      delta = adm.relax(kDt);
    }
    // 恢复首拍同时主手横向移动 +0.02m：横向必须 100% 透传，z 向不得跳回 -0.10m。
    teleop_pose.m[3] = 0.02;
    cmd = flex_teleop::poseMultiply(teleop_pose, delta);
    const auto resumed = adm.constrainCommand(
      teleop_pose, cmd, true, last_cmd, kDt);
    CHECK_NEAR(resumed.m[3], 0.02, 1e-9);
    CHECK(resumed.m[11] > -0.01);
  }

  // 23) 重物防抬升锁死保护：向下拉力饱和（dir.z < -0.5）时不冻结向上抬起；
  //     附加动态死区能吸收搬运惯性力
  {
    flex_teleop::EndEffectorAdmittance adm;
    double w[6];
    // 模拟 60N 向下重力（未去重前）导致 -z 饱和
    force(0.0, 0.0, -60.0, w);
    for (int i = 0; i < 1000; ++i) {
      adm.update(w, kDt);
    }
    CHECK(adm.saturated());
    CHECK(adm.offset()[2] < -0.048);
    const auto teleop_pose = flex_teleop::identity();
    const auto last_cmd = flex_teleop::identity();
    auto lift = flex_teleop::identity();
    lift.m[11] = 0.02;  // 向上抬起 +2cm
    const auto out = adm.constrainCommand(
      teleop_pose, lift, true, last_cmd, kDt);
    CHECK_NEAR(out.m[11], 0.02, 1e-9);  // 必须允许抬升

    // 附加 3N 动态死区（总死区 2+3=5N）：4N 惯性力不动作
    flex_teleop::EndEffectorAdmittance adm2;
    force(0.0, 0.0, 4.0, w);
    for (int i = 0; i < 100; ++i) {
      adm2.update(w, kDt, 3.0);
    }
    CHECK_NEAR(adm2.offsetNorm(), 0.0, 1e-12);
  }

  std::printf(
    "test_end_effector_admittance: %d checks, %d failures\n",
    g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
