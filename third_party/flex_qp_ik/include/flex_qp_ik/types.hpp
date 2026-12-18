// SPDX-License-Identifier: BSD-3-Clause
//
// 公共类型别名。放在单独头里，避免 flex_qp_ik.hpp 与 qp_assembly.hpp
// 各自重复声明 JointArray（同类型合法，但收拢成一处更清楚）。
#pragma once

#include <array>
#include <cstddef>

#include "srs_dh_model/srs_geometry.hpp"

namespace flex_qp_ik
{

using JointArray = std::array<double, srs_dh_model::kArmDoF>;

/// 关节索引的"未配置"哨兵。机器人特定的中间腕轴必须由适配层显式给出，
/// 库默认值不能假设某一台臂的 J6 是 index 5。
inline constexpr std::size_t kAutoJointIndex = srs_dh_model::kArmDoF;

}  // namespace flex_qp_ik
