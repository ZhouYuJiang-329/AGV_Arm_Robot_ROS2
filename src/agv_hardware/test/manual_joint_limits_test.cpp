#include "agv_hardware/manual_joint_limits.hpp"
#include <limits>
#include <stdexcept>
int main()
{
    std::array<double, 6> current{}, target{};
    std::string error;
    auto check = [](bool v) { if (!v) throw std::runtime_error("manual joint validation failed"); };
    check(agv_hardware::manualJointTarget(current, 2, 0.01, 0.05, target, error));
    check(target[2] == 0.01 && target[0] == 0);
    check(!agv_hardware::manualJointTarget(current, 6, 0.01, 0.05, target, error));
    check(!agv_hardware::manualJointTarget(current, 0, 0.2, 0.05, target, error));
    check(agv_hardware::manualJointTarget(current, 0, 0.01, 0.5, target, error));
    check(agv_hardware::manualJointTarget(current, 0, 0.01, 1.0, target, error));
    check(!agv_hardware::manualJointTarget(current, 0, 0.01, 1.01, target, error));
    current[0] = 2.999;
    check(!agv_hardware::manualJointTarget(current, 0, 0.01, 0.05, target, error));
    current[0] = std::numeric_limits<double>::quiet_NaN();
    check(!agv_hardware::manualJointTarget(current, 1, 0.01, 0.05, target, error));
}
