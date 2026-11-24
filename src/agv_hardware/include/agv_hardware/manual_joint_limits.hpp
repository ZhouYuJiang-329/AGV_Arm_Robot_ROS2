#pragma once
#include <array>
#include <cmath>
#include <string>

namespace agv_hardware {
// Conservative bounds match the six arm2 joints in agv_description/urdf/agv.xacro.
inline bool manualJointTarget(const std::array<double, 6>& current, std::size_t index,
                              double delta, double speed, std::array<double, 6>& target,
                              std::string& error)
{
    if (index >= 6 || !std::isfinite(delta) || std::abs(delta) < 1e-6 ||
        std::abs(delta) > 5.0 * 3.141592653589793 / 180.0 + 1e-10 ||
        !std::isfinite(speed) || speed < 0.01 || speed > 1.0) {
        error = "关节、步长或速度非法（单步最多5度，关节速度比例1%至100%）";
        return false;
    }
    target = current;
    target[index] += delta;
    for (std::size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(current[i]) || !std::isfinite(target[i]) ||
            std::abs(current[i]) > 3.0 || std::abs(target[i]) > 3.0) {
            error = "实际关节或目标超出工程arm2限位[-3,3]rad";
            return false;
        }
    }
    return true;
}
} // namespace agv_hardware
