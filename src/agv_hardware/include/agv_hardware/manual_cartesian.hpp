#pragma once
#include <rokae/utility.h>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>

namespace agv_hardware {
inline Eigen::Matrix4d sdkPoseMatrix(const std::array<double, 6>& pose)
{
    std::array<double, 16> data;
    rokae::Utils::postureToTransArray(pose, data);
    Eigen::Matrix4d matrix;
    rokae::Utils::arrayToTransMatrix_all(data, matrix);
    return matrix;
}
inline std::array<double, 6> sdkMatrixPose(const Eigen::Matrix4d& matrix)
{
    std::array<double, 16> data;
    std::array<double, 6> pose;
    rokae::Utils::transMatrixToArray_all(matrix, data);
    rokae::Utils::transArrayToPosture(data, pose);
    return pose;
}
inline bool manualCartesianTarget(const std::array<double, 6>& current,
                                  const Eigen::Matrix3d& base_in_ref,
                                  unsigned axis, unsigned frame, double delta,
                                  double linear_speed, double angular_speed,
                                  std::array<double, 6>& target, std::string& error)
{
    constexpr double pi = 3.141592653589793;
    if (axis > 5 || frame > 1 || !std::isfinite(delta) || std::abs(delta) < 1e-7 ||
        std::abs(delta) > (axis < 3 ? 0.005 : 2*pi/180) + 1e-12 ||
        !std::isfinite(linear_speed) || linear_speed < 0.0001 || linear_speed > 0.3 ||
        !std::isfinite(angular_speed) || angular_speed < 0.1*pi/180 || angular_speed > 90*pi/180) {
        error = "笛卡尔参数非法：单步最多5mm/2度，速度0.1~300mm/s、0.1~90度/s";
        return false;
    }
    for (double value : current) if (!std::isfinite(value)) { error="末端位姿无效"; return false; }
    if (!base_in_ref.allFinite() ||
        !(base_in_ref.transpose()*base_in_ref).isApprox(Eigen::Matrix3d::Identity(),1e-7) ||
        std::abs(base_in_ref.determinant()-1) > 1e-7) {
        error="SDK基座/参考系转换无效"; return false;
    }
    Eigen::Matrix4d matrix = sdkPoseMatrix(current);
    const Eigen::Matrix3d rotation = matrix.block<3,3>(0,0);
    const Eigen::Vector3d direction = (frame == 0 ? base_in_ref : rotation).col(axis % 3);
    if (axis < 3) matrix.block<3,1>(0,3) += direction * delta;
    else matrix.block<3,3>(0,0) = Eigen::AngleAxisd(delta,direction).toRotationMatrix()*rotation;
    target = sdkMatrixPose(matrix);
    return true;
}
inline bool manualPoseReached(const std::array<double, 6>& actual,
                              const std::array<double, 6>& target,
                              double position_tolerance_m = 0.0001,
                              double angular_tolerance_rad = 0.0005)
{
    for (double value : actual) if (!std::isfinite(value)) return false;
    for (double value : target) if (!std::isfinite(value)) return false;
    const Eigen::Matrix4d a=sdkPoseMatrix(actual), b=sdkPoseMatrix(target);
    return (a.block<3,1>(0,3)-b.block<3,1>(0,3)).norm() <= position_tolerance_m &&
        Eigen::AngleAxisd(a.block<3,3>(0,0).transpose()*b.block<3,3>(0,0)).angle()
            <= angular_tolerance_rad;
}
inline bool manualCartesianJointCheck(const std::array<double, 6>& start,
                                      const std::array<double, 6>& candidate,
                                      std::string* error = nullptr)
{
    constexpr double rad_to_deg = 180.0/3.141592653589793;
    for (std::size_t i=0;i<6;++i) {
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(6) << "J" << i+1;
        if (!std::isfinite(start[i]) || !std::isfinite(candidate[i])) {
            detail << "实际关节或SDK逆解无效";
        } else if (std::abs(start[i])>3.0) {
            detail << "实际值 " << start[i] << " rad 超出工程限位[-3,3]rad，请先核对实际限位与反馈";
        } else if (std::abs(candidate[i])>3.0) {
            detail << "目标 " << candidate[i] << " rad (" << candidate[i]*rad_to_deg
                   << "°) 超出工程" << (candidate[i]<-3.0 ? "下限 -3" : "上限 +3")
                   << " rad；当前 " << start[i] << " rad。请在关节页向限位内调整姿态后重试";
        } else if (std::abs(candidate[i]-start[i])>5.0/rad_to_deg) {
            detail << "逆解关节变化 " << (candidate[i]-start[i])*rad_to_deg
                   << "° 超过5°，拒绝可能的关节跳变";
        } else {
            continue;
        }
        if (error) *error=detail.str();
        return false;
    }
    return true;
}
} // namespace agv_hardware
