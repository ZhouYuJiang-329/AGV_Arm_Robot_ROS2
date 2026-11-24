#include "agv_hardware/manual_cartesian.hpp"
#include <stdexcept>
#include <limits>
using namespace agv_hardware;
void check(bool value) { if(!value) throw std::runtime_error("cartesian frame/limit test failed"); }
int main() {
    constexpr double pi=3.141592653589793;
    const double speed=0.001, omega=pi/360;
    std::array<double,6> pose{0.4,0.2,0.3,0,0,pi/2}, target;
    std::string error;
    const Eigen::Matrix3d identity=Eigen::Matrix3d::Identity();
    check(manualCartesianTarget(pose,identity,0,0,0.001,speed,omega,target,error));
    check(std::abs(target[0]-0.401)<1e-10 && std::abs(target[1]-0.2)<1e-10);
    check(manualCartesianTarget(pose,identity,0,1,0.001,speed,omega,target,error));
    check(std::abs(target[0]-0.4)<1e-10 && std::abs(target[1]-0.201)<1e-10);
    const Eigen::Matrix3d base=Eigen::AngleAxisd(pi/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    check(manualCartesianTarget(pose,base,0,0,-0.001,speed,omega,target,error));
    check(std::abs(target[1]-0.199)<1e-10);
    check(manualCartesianTarget(pose,identity,3,1,0.01,speed,omega,target,error));
    const Eigen::Matrix4d before=sdkPoseMatrix(pose), after=sdkPoseMatrix(target);
    const Eigen::Matrix3d expected=before.block<3,3>(0,0)*Eigen::AngleAxisd(0.01,Eigen::Vector3d::UnitX()).toRotationMatrix();
    check(after.block<3,3>(0,0).isApprox(expected,1e-10));
    check(after.block<3,1>(0,3).isApprox(before.block<3,1>(0,3),1e-10));
    check(!manualPoseReached(pose,target));
    check(manualPoseReached(pose,pose));
    auto wrap=pose; wrap[5]-=2*pi;
    check(manualPoseReached(pose,wrap));
    check(!manualCartesianTarget(pose,identity,0,0,0.01,speed,omega,target,error));
    check(!manualCartesianTarget(pose,identity,3,0,pi/10,speed,omega,target,error));
    check(!manualCartesianTarget(pose,identity,0,2,0.001,speed,omega,target,error));
    check(!manualCartesianTarget(pose,identity,0,0,0.001,speed,pi,target,error));
    check(manualCartesianTarget(pose,identity,0,0,0.001,0.3,pi/2,target,error));
    check(!manualCartesianTarget(pose,identity,0,0,0.001,0.301,omega,target,error));
    check(!manualCartesianTarget(pose,identity,0,0,0.001,speed,91*pi/180,target,error));
    auto bad=pose; bad[0]=std::numeric_limits<double>::quiet_NaN();
    check(!manualCartesianTarget(bad,identity,0,0,0.001,speed,omega,target,error));
    std::array<double,6> joints{}, candidate{};
    candidate[2]=0.01; check(manualCartesianJointCheck(joints,candidate));
    candidate[2]=0.2; check(!manualCartesianJointCheck(joints,candidate));
    candidate[2]=3.1; check(!manualCartesianJointCheck(joints,candidate));
    joints={1.717295,-2.058967,-2.004359,-2.999767,-1.664501,0.254413};
    candidate={1.717608,-2.059047,-2.001641,-3.000113,-1.661728,0.254034};
    check(!manualCartesianJointCheck(joints,candidate,&error));
    check(error.find("J4")!=std::string::npos && error.find("下限 -3")!=std::string::npos);
    check(error.find("跳变")==std::string::npos);
    candidate=joints; candidate[3]+=0.01;
    check(manualCartesianJointCheck(joints,candidate,&error));
    candidate=joints; candidate[0]+=0.1;
    check(!manualCartesianJointCheck(joints,candidate,&error));
    check(error.find("J1")!=std::string::npos && error.find("跳变")!=std::string::npos);
}
