#include "agv_hardware/robot_controller.hpp"
#include "agv_hardware/manual_joint_limits.hpp"
#include "agv_hardware/manual_cartesian.hpp"
#include <iostream>
#include <chrono>
#include <thread>
#include <sstream>
#include <algorithm>
#include <cmath>

namespace agv_hardware {

RobotController::RobotController(const AgvConfig& config)
    : config_(config)
    , robot_(std::make_shared<rokae::xMateRobot>())
{
}

RobotController::~RobotController()
{
    disconnect();
}

bool RobotController::connect()
{
    if (is_connected_) {
        return true;
    }
    
    try {
        robot_->connectToRobot(config_.robot_ip, config_.local_ip);
        is_connected_ = true;
        std::cout << "[RobotController] 已连接到机器人：" << config_.robot_ip << std::endl;
        return true;
    }
    catch (const rokae::NetworkException& e) {
        std::cerr << "[RobotController] 网络连接错误：" << e.what() << std::endl;
        return false;
    }
    catch (const rokae::ExecutionException& e) {
        std::cerr << "[RobotController] 执行错误：" << e.what() << std::endl;
        return false;
    }
}

void RobotController::disconnect()
{
    if (!is_connected_) {
        return;
    }
    
    deactivate();
    
    try {
        ec_.clear();
        robot_->disconnectFromRobot(ec_);
        is_connected_ = false;
        std::cout << "[RobotController] 已断开连接" << std::endl;
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 断开连接异常：" << e.what() << std::endl;
    }
}

//   enum class OperationState {
//     idle             = 0, ///< 机器人静止
//     jog              = 1, ///< jog状态(未运动)
//     rtControlling    = 2, ///< 实时模式控制中
//     drag             = 3, ///< 拖动已开启
//     rlProgram        = 4, ///< RL工程运行中
//     demo             = 5, ///< Demo演示中
//     dynamicIdentify  = 6, ///< 动力学辨识中
//     frictionIdentify = 7, ///< 摩擦力辨识中
//     loadIdentify     = 8, ///< 负载辨识中
//     moving           = 9, ///< 机器人运动中
//     jogging          = 10, ///< Jog运动中
//     unknown          = Unknown ///< 未知
//   };
rokae::OperationState RobotController::GetRobotState()
{
    if (!is_connected_) {
        return rokae::OperationState::unknown;
    }
    
    try {
        ec_.clear();
        auto state = robot_->operationState(ec_);
        if (!ec_) {
            return state;
        }
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 获取机器人状态异常：" << e.what() << std::endl;
    }
    return rokae::OperationState::unknown;
}
bool RobotController::activate()
{
    if (!is_connected_) {
        std::cerr << "[RobotController] 未连接，无法激活" << std::endl;
        return false;
    }
    if (config_.manual_start_unpowered) {
        if (config_.rt_mode) return false;
        std::cout << "[RobotController] 标定只读连接就绪，等待操作者使能后上电" << std::endl;
        return true;
    }
    
    try {
        ec_.clear();
        
        // 设置网络容差
        robot_->setRtNetworkTolerance(config_.rt_network_tolerance_ms, ec_);
        
        if (config_.rt_mode) {
            // === 实时模式初始化 ===
            std::cout << "[RobotController] 正在初始化实时模式..." << std::endl;
            
            robot_->setMotionControlMode(rokae::MotionControlMode::RtCommand, ec_);
            robot_->setOperateMode(rokae::OperateMode::automatic, ec_);
            robot_->setPowerState(true, ec_);
            
            // 启动状态接收
            robot_->startReceiveRobotState(std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});
            
            rt_controller_ = robot_->getRtMotionController().lock();
            if (!rt_controller_) {
                std::cerr << "[RobotController] 获取 RT 控制器失败" << std::endl;
                return false;
            }
            
            rt_controller_->startMove(rokae::RtControllerMode::jointPosition);
            is_rt_mode_ = true;
            
            std::cout << "[RobotController] 实时模式激活完成" << std::endl;
        } else {
            // === 非实时模式初始化 ===
            std::cout << "[RobotController] 正在初始化非实时模式..." << std::endl;
            
            robot_->setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec_);
            robot_->setOperateMode(rokae::OperateMode::automatic, ec_);
            robot_->setPowerState(true, ec_);
            
            // 非实时模式需要设置默认速度
            robot_->setDefaultSpeed(config_.default_speed, ec_);
            robot_->adjustSpeedOnline(config_.speed_ratio, ec_);
            robot_->moveReset(ec_);
            
            is_rt_mode_ = false;
            
            std::cout << "[RobotController] 非实时模式激活完成" << std::endl;
        }
        
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 激活异常：" << e.what() << std::endl;
        return false;
    }
}

void RobotController::deactivate()
{
    if (config_.manual_start_unpowered && !manual_control_activated_) return;
    manual_pending_ = false;
    manual_cartesian_pending_ = false;
    try {
        if (is_rt_mode_ && rt_controller_) {
            rt_controller_->stopLoop();
            rt_controller_->stopMove();
            rt_controller_.reset();
        } else if (!is_rt_mode_) {
            ec_.clear();
            robot_->stop(ec_);
            robot_->moveReset(ec_);
        }
        
        ec_.clear();
        robot_->stopReceiveRobotState();
        robot_->setPowerState(false, ec_);
        
        is_rt_mode_ = false;
        nrt_executing_ = false;
        callback_init_ = 0;
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 停用异常：" << e.what() << std::endl;
    }
}

std::array<double, 6> RobotController::getJointPositions()
{
    std::array<double, 6> positions{};
    readJointPositions(positions);
    return positions;
}

bool RobotController::readJointPositions(std::array<double, 6>& positions)
{
    if (!is_connected_) {
        return false;
    }
    
    try {
        ec_.clear();
        auto joint_pos = robot_->jointPos(ec_);
        if (!ec_) {
            for (size_t i = 0; i < 6; ++i) {
                if (!std::isfinite(joint_pos[i])) return false;
            }
            for (size_t i = 0; i < 6; ++i) {
                positions[i] = joint_pos[i];
            }
            return true;
        }
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 读取关节位置异常：" << e.what() << std::endl;
    }
    
    return false;
}

bool RobotController::manualReady(std::string& message)
{
    if (!is_connected_ || config_.rt_mode) {
        message = "手动步进需要已激活的非实时SDK连接";
        return false;
    }
    ec_.clear();
    const auto state = robot_->operationState(ec_);
    if (ec_ || state != rokae::OperationState::idle) {
        message = "机械臂未处于空闲状态，或状态读取失败";
        return false;
    }
    if (manual_pending_) {
        if (manual_cartesian_pending_) {
            std::array<double,6> pose;
            if (!readCartesianPose(pose) || !manualPoseReached(pose,manual_pose_target_)) {
                message="上一步笛卡尔运动尚未到位，请先停止或等待到位";
                return false;
            }
        } else {
        std::array<double, 6> actual;
        if (!readJointPositions(actual)) { message = "无法确认上一步运动已完成"; return false; }
        for (std::size_t i = 0; i < 6; ++i) {
            if (std::abs(actual[i] - manual_target_[i]) > 0.0005) {
                message = "上一步运动尚未到位，拒绝追加或覆盖指令";
                return false;
            }
        }
        }
        manual_pending_ = false;
        manual_cartesian_pending_ = false;
    }
    return true;
}

rokae::PowerState RobotController::getPowerState()
{
    if (!is_connected_) return rokae::PowerState::unknown;
    ec_.clear();
    const auto power = robot_->powerState(ec_);
    return ec_ ? rokae::PowerState::unknown : power;
}

bool RobotController::enableManualControl(std::string& message)
{
    if (!manualReady(message)) return false;
    if (config_.manual_start_unpowered) {
        ec_.clear();
        robot_->setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec_);
        if (ec_) { message = ec_.message(); return false; }
        robot_->setOperateMode(rokae::OperateMode::automatic, ec_);
        if (ec_) { message = ec_.message(); return false; }
        robot_->setDefaultSpeed(config_.default_speed, ec_);
        if (ec_) { message = ec_.message(); return false; }
        // Explicit per-command speed is authoritative in the dedicated manual session.
        // Configure only while idle and before enabling power, never during a move.
        robot_->adjustSpeedOnline(1.0, ec_);
        if (ec_) { message = ec_.message(); return false; }
        manual_control_activated_ = true;
        robot_->setPowerState(true, ec_);
        if (ec_) { message = ec_.message(); return false; }
    }
    if (getPowerState() != rokae::PowerState::on) {
        message = "机械臂尚未上电，或安全条件不满足";
        return false;
    }
    return true;
}

bool RobotController::manualJointMove(std::size_t index, double delta, double speed,
                                     std::array<double, 6>& target, std::string& message)
{
    if (!manualReady(message)) return false;
    if (getPowerState() != rokae::PowerState::on) {
        message = "机械臂未上电，拒绝步进"; return false;
    }
    std::array<double, 6> current;
    if (!readJointPositions(current)) { message = "实际关节读取失败"; return false; }
    if (!manualJointTarget(current, index, delta, speed, target, message)) return false;
    return queueManualJointTarget(target, speed, message);
}

bool RobotController::manualMoveTarget(bool cartesian, const std::array<double, 6>& target,
                                      double speed, const std::function<bool()>& can_start,
                                      std::string& message)
{
    if (!std::isfinite(speed) || speed < 0.01 || speed > 1.0 ||
        !std::all_of(target.begin(), target.end(), [](double value) { return std::isfinite(value); })) {
        message = "目标值或速度比例无效";
        return false;
    }
    if (!manualReady(message)) return false;
    if (getPowerState() != rokae::PowerState::on) {
        message = "机械臂未上电";
        return false;
    }
    std::array<double, 6> current;
    if (!readJointPositions(current)) { message = "实际关节读取失败"; return false; }
    auto joint_target = target;
    if (cartesian) {
        const auto tool = robot_->toolset(ec_);
        if (ec_) { message = ec_.message(); return false; }
        auto pose = robot_->cartPosture(rokae::CoordinateType::endInRef, ec_);
        if (ec_) { message = ec_.message(); return false; }
        std::copy_n(target.begin(), 3, pose.trans.begin());
        std::copy_n(target.begin() + 3, 3, pose.rpy.begin());
        joint_target = robot_->model().calcIk(pose, tool, ec_);
        if (ec_) { message = "SDK 逆解失败：" + ec_.message(); return false; }
        const auto verified = robot_->toolset(ec_);
        if (ec_ || tool.end.trans != verified.end.trans || tool.end.rpy != verified.end.rpy ||
            tool.ref.trans != verified.ref.trans || tool.ref.rpy != verified.ref.rpy) {
            message = "无法确认工具和工件参考系保持一致";
            return false;
        }
    }
    const auto within_limit = [](double value) { return std::isfinite(value) && std::abs(value) <= 3.0; };
    if (!std::all_of(current.begin(), current.end(), within_limit) ||
        !std::all_of(joint_target.begin(), joint_target.end(), within_limit)) {
        message = "实际关节或目标超出工程 arm2 限位 [-3,3] rad";
        return false;
    }
    std::array<double, 6> verified_joints;
    if (!readJointPositions(verified_joints)) { message = "无法复核实际关节"; return false; }
    for (std::size_t i = 0; i < current.size(); ++i) {
        if (std::abs(verified_joints[i] - current[i]) > 0.0005) {
            message = "目标检查期间机械臂发生移动，请停稳后重试";
            return false;
        }
    }
    if (!manualReady(message) || !queueManualJointTarget(joint_target, speed, message, can_start)) return false;
    if (cartesian) {
        manual_cartesian_pending_ = true;
        manual_pose_target_ = target;
    }
    message = "绝对目标已接收，等待实际反馈到位";
    return true;
}

bool RobotController::queueManualJointTarget(const std::array<double, 6>& target, double speed,
                                             std::string& message, const std::function<bool()>& can_start)
{
    if (can_start && !can_start()) { message = "手动控制心跳已超时"; return false; }
    ec_.clear();
    robot_->moveReset(ec_);
    if (ec_) { message = ec_.message(); return false; }
    rokae::JointPosition position;
    position.joints.assign(target.begin(), target.end());
    rokae::MoveAbsJCommand command(position);
    command.jointSpeed = speed;
    command.zone = 0.0;
    robot_->moveAppend(command, current_cmd_id_, ec_);
    if (ec_) { message = ec_.message(); return false; }
    if (can_start && !can_start()) {
        robot_->moveReset(ec_);
        message = "手动控制心跳已超时，未启动运动";
        return false;
    }
    robot_->moveStart(ec_);
    if (ec_) { message = ec_.message(); robot_->moveReset(ec_); return false; }
    nrt_executing_ = true;
    manual_target_ = target;
    manual_pending_ = true;
    manual_cartesian_pending_ = false;
    message = "单步指令已接收，等待实际关节到位";
    return true;
}

bool RobotController::stopManualMotion(std::string& message)
{
    if (!is_connected_ || config_.rt_mode) {
        message = "没有可用的非实时机械臂连接"; return false;
    }
    ec_.clear();
    robot_->stop(ec_);
    if (ec_) { message = ec_.message(); return false; }
    robot_->moveReset(ec_);
    if (ec_) { message = ec_.message(); return false; }
    nrt_executing_ = false;
    manual_pending_ = false;
    manual_cartesian_pending_ = false;
    message = "停止与清空运动队列指令已发送，请以实际反馈确认停稳";
    return true;
}

std::array<double, 6> RobotController::getPosturePositions()
{
    std::array<double, 6> positions{};
    readCartesianPose(positions);
    return positions;
}

bool RobotController::readCartesianPose(std::array<double,6>& positions)
{
    if (!is_connected_) {
        return false;
    }
    
    try {
        ec_.clear();
        auto joint_pos = robot_->posture(rokae::CoordinateType::endInRef, ec_);
        if (!ec_) {
            for (double value : joint_pos) if (!std::isfinite(value)) return false;
            for (size_t i = 0; i < 6; ++i) {
                positions[i] = joint_pos[i];
            }
            return true;
        }
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 读取关节位置异常：" << e.what() << std::endl;
    }
    
    return false;
}

bool RobotController::manualCartesianMove(unsigned axis, unsigned frame, double delta,
    double linear_speed, double angular_speed, std::array<double,6>& target, std::string& message)
{
    return prepareManualCartesian(axis,frame,delta,linear_speed,angular_speed,target,message,true);
}

bool RobotController::previewManualCartesian(unsigned axis, unsigned frame, double delta,
    double linear_speed, double angular_speed, std::array<double,6>& target, std::string& message)
{
    return prepareManualCartesian(axis,frame,delta,linear_speed,angular_speed,target,message,false);
}

bool RobotController::prepareManualCartesian(unsigned axis, unsigned frame, double delta,
    double linear_speed, double angular_speed, std::array<double,6>& target, std::string& message, bool execute)
{
    if (!manualReady(message)) return false;
    if (execute && getPowerState()!=rokae::PowerState::on) { message="机械臂未上电，拒绝笛卡尔步进"; return false; }
    std::array<double,6> current, joints;
    if (!readCartesianPose(current) || !readJointPositions(joints)) { message="实际位姿读取失败"; return false; }
    ec_.clear();
    auto tool=robot_->toolset(ec_);
    if (ec_) { message=ec_.message(); return false; }
    const auto base=robot_->baseFrame(ec_);
    if (ec_) { message=ec_.message(); return false; }
    std::array<double,6> ref;
    for (int i=0;i<3;++i) { ref[i]=tool.ref.trans[i]; ref[i+3]=tool.ref.rpy[i]; }
    const Eigen::Matrix3d basis=sdkPoseMatrix(ref).block<3,3>(0,0).transpose()*sdkPoseMatrix(base).block<3,3>(0,0);
    if (!manualCartesianTarget(current,basis,axis,frame,delta,linear_speed,angular_speed,target,message)) return false;
    auto goal=robot_->cartPosture(rokae::CoordinateType::endInRef,ec_);
    if (ec_) { message=ec_.message(); return false; }
    const Eigen::Matrix4d start=sdkPoseMatrix(current), finish=sdkPoseMatrix(target);
    auto model=robot_->model();
    auto previous = joints;
    // Check five points on the short straight/rotational path using the active toolset.
    for (int sample=1;sample<=5;++sample) {
        const double u=sample/5.0;
        Eigen::Matrix4d waypoint=Eigen::Matrix4d::Identity();
        waypoint.block<3,1>(0,3)=(1-u)*start.block<3,1>(0,3)+u*finish.block<3,1>(0,3);
        waypoint.block<3,3>(0,0)=Eigen::Quaterniond(start.block<3,3>(0,0)).slerp(
            u,Eigen::Quaterniond(finish.block<3,3>(0,0))).toRotationMatrix();
        const auto pose=sdkMatrixPose(waypoint);
        for (int i=0;i<3;++i) { goal.trans[i]=pose[i]; goal.rpy[i]=pose[i+3]; }
        const auto solution=model.calcIk(goal,tool,ec_);
        if (ec_) { message="SDK逆解失败："+ec_.message(); return false; }
        if (!manualCartesianJointCheck(joints,solution,&message) || !manualCartesianJointCheck(previous,solution,&message)) {
            message += "; 路径检查点="+std::to_string(sample);
            return false;
        }
        previous = solution;
    }
    const auto verify_tool=robot_->toolset(ec_);
    if (ec_) { message=ec_.message(); return false; }
    if (tool.end.trans!=verify_tool.end.trans || tool.end.rpy!=verify_tool.end.rpy ||
        tool.ref.trans!=verify_tool.ref.trans || tool.ref.rpy!=verify_tool.ref.rpy) {
        message="工具/工件坐标系发生变化，请重新确认"; return false;
    }
    std::array<double,6> verify;
    if (!readJointPositions(verify) || !manualReady(message)) return false;
    for (int i=0;i<6;++i) if (std::abs(verify[i]-joints[i])>0.0005) {
        message="检查期间机械臂发生移动，已拒绝"; return false;
    }
    if (!execute) { message="目标预检通过（未发送运动指令）"; return true; }
    robot_->moveReset(ec_);
    if (ec_) { message="moveReset: "+ec_.message(); return false; }
    rokae::MoveLCommand command(goal,linear_speed*1000.0,0.0);
    command.rotSpeed=angular_speed;
    robot_->moveAppend(command,current_cmd_id_,ec_);
    if (ec_) { message="MoveL moveAppend: "+ec_.message(); return false; }
    robot_->moveStart(ec_);
    if (ec_) { message="MoveL moveStart: "+ec_.message(); robot_->moveReset(ec_); return false; }
    nrt_executing_=true;
    manual_pending_=manual_cartesian_pending_=true;
    manual_pose_target_=target;
    message="笛卡尔步进已接收，等待实际TCP到位";
    return true;
}

bool RobotController::sendJointCommand(const std::array<double, 6>& joints)
{
    if (config_.rt_mode) {
        // 实时模式：更新命令缓存，由 RT 循环执行
        std::lock_guard<std::mutex> lock(command_mutex_);
        joint_commands_ = joints;
        return true;
    } else {
        // 非实时模式：直接发送命令
        return sendNrtJointCommand(joints);
    }
}

bool RobotController::sendCartesianCommand(const std::vector<std::array<double, 6>>& points,
                                           const std::string& move_type, double speed)
{
    if (config_.rt_mode) {
        // 实时模式：暂不支持笛卡尔空间实时控制
        std::cerr << "[RobotController] 实时模式暂不支持笛卡尔空间控制" << std::endl;
        return false;
    } else {
        // 非实时模式：直接发送命令
        return sendNrtCartesianCommand(points, move_type, speed);
    }
}

bool RobotController::waitForMotionComplete(int timeout_ms,
                                             const std::array<double, 6>* cartesian_target)
{
    auto start = std::chrono::steady_clock::now();
    
    while (nrt_executing_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (getPowerState() != rokae::PowerState::on) {
            std::cerr << "[RobotController] 运动等待期间电源或安全状态异常" << std::endl;
            ec_.clear();
            robot_->stop(ec_);
            nrt_executing_ = false;
            return false;
        }
        
        // 检查机器人实际状态
        try {
            ec_.clear();
            auto state = robot_->operationState(ec_);
            if (!ec_) {
                if (state == rokae::OperationState::idle) {
                    std::array<double, 6> actual;
                    // Match the NRT path's 0.5 mm zone with a small feedback tolerance.
                    if (!cartesian_target ||
                        (readCartesianPose(actual) &&
                         manualPoseReached(actual, *cartesian_target, 0.001, 0.005))) {
                        nrt_executing_ = false;
                        break;
                    }
                }
            }
        } catch (...) {
            // 忽略异常
        }
        
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count();
        if (elapsed > timeout_ms) {
            std::cerr << "[RobotController] 等待超时 " << timeout_ms << "ms" << std::endl;
            // 尝试停止运动
            ec_.clear();
            robot_->stop(ec_);
            nrt_executing_ = false;
            return false;
        }
    }
    
    return true;
}

bool RobotController::sendNrtJointCommand(const std::array<double, 6>& joints)
{
    try {
        // 如果当前正在执行，先停止并重置，允许新命令覆盖
        if (nrt_executing_) {
            std::cout << "[RobotController] 停止当前运动以执行新命令..." << std::endl;
            ec_.clear();
            robot_->moveReset(ec_);
            nrt_executing_ = false;
        }
        
        // 参数检查
        for (size_t i = 0; i < 6; ++i) {
            if (joints[i] < -3.142 || joints[i] > 3.142) {
                std::cerr << "[RobotController] 关节 " << i << " 角度 " << joints[i] 
                          << " 可能超出范围" << std::endl;
            }
        }
        
        rokae::JointPosition target;
        target.joints = std::vector<double>(joints.begin(), joints.end());
        
        rokae::MoveAbsJCommand cmd(target);
        
        std::string cmd_id;
        ec_.clear();
        
        robot_->moveAppend(cmd, cmd_id, ec_);
        if (ec_) {
            std::cerr << "[RobotController] moveAppend 失败：" << ec_.message() << std::endl;
            return false;
        }
        
        nrt_executing_ = true;
        current_cmd_id_ = cmd_id;
        
        ec_.clear();
        robot_->moveStart(ec_);
        if (ec_) {
            std::cerr << "[RobotController] moveStart 失败：" << ec_.message() << std::endl;
            nrt_executing_ = false;
            return false;
        }
        
        std::cout << "[RobotController] 发送关节命令成功：ID=" << cmd_id << std::endl;
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 发送关节命令异常：" << e.what() << std::endl;
        nrt_executing_ = false;
        return false;
    }
}

bool RobotController::sendNrtCartesianCommand(const std::vector<std::array<double, 6>>& points,
                                               const std::string& move_type, double speed)
{

    try {
        // 如果当前正在执行，先停止并重置，允许新命令覆盖
        if (nrt_executing_) {
            std::cout << "[RobotController] 停止当前笛卡尔运动以执行新命令..." << std::endl;
          
            ec_.clear();
            robot_->moveReset(ec_);
            nrt_executing_ = false;
        }
      
        ec_.clear();
        robot_->moveReset(ec_);
        if (ec_) {
            std::cerr << "[RobotController] 重置笛卡尔命令队列失败：" << ec_.message() << std::endl;
            return false;
        }
        
        for (const auto& point : points) {
            if (move_type == "joint") {
                // 关节空间运动
                rokae::JointPosition target;
                target.joints = std::vector<double>(point.begin(), point.end());
                rokae::MoveAbsJCommand cmd(target);
                
                cmd.speed = speed > 0 ? speed : config_.default_speed;
                cmd.zone = config_.nrt_zone;
                
                ec_.clear();
                robot_->moveAppend(cmd, current_cmd_id_, ec_);
            } else {
                // 笛卡尔空间运动
                rokae::CartesianPosition target;
                target.trans[0] = point[0];  // X
                target.trans[1] = point[1];  // Y
                target.trans[2] = point[2];  // Z
                target.rpy[0] = point[3];    // Rx
                target.rpy[1] = point[4];    // Ry
                target.rpy[2] = point[5];    // Rz
                std::cerr << "[RobotController] 笛卡尔点：" << point[0] << ", " << point[1] << ", " << point[2] << ", "
                          << point[3] << ", " << point[4] << ", " << point[5] << std::endl;
                rokae::MoveLCommand cmd(target);
                cmd.speed = speed > 0 ? speed : 200.0;  // mm/s
                cmd.zone = 0.5;  // mm
                
                ec_.clear();
                robot_->moveAppend(cmd, current_cmd_id_, ec_);
            }
            
            if (ec_) {
                std::cerr << "[RobotController] 添加笛卡尔命令失败：" << ec_.message() << std::endl;
                return false;
            }
        }
        
        ec_.clear();
        robot_->moveStart(ec_);
        if (ec_) {
            std::cerr << "[RobotController] moveStart movl失败：" << ec_.message() << std::endl;
         
            return false;
        }
        nrt_executing_ = true;

        std::cout << "[RobotController] 发送非实时笛卡尔命令：点数=" << points.size() 
                  << ", 类型=" << move_type << ", 速度=" << speed << std::endl;
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "[RobotController] 发送非实时笛卡尔命令异常：" << e.what() << std::endl;
        return false;
    }
}

} // namespace agv_hardware
