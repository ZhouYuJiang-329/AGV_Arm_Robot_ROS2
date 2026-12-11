#pragma once

#include "rokae/robot.h"
#include "rokae/data_types.h"
#include "agv_hardware/config.hpp"
#include <array>
#include <vector>
#include <string>
#include <memory>
#include <atomic>
#include <mutex>
#include <functional>

namespace agv_hardware {

/**
 * @brief 机器人控制器封装类
 * 
 * 负责与珞石机器人控制器通信，执行运动控制命令，读取机器人状态
 */
class RobotController {
public:
    std::shared_ptr<rokae::xMateRobot> robot_;
    error_code ec_;
    /**
     * @brief 构造函数
     * @param config 配置参数
     */
    explicit RobotController(const AgvConfig& config);
    
    /// @brief 析构函数
    virtual ~RobotController();

    /**
     * @brief 连接到机器人控制器
     * @return true=连接成功，false=连接失败
     */
    bool connect();
    
    /**
     * @brief 断开与机器人控制器的连接
     */
    void disconnect();
    
    /**
     * @brief 检查是否已连接
     * @return true=已连接，false=未连接
     */
    bool isConnected() const { return is_connected_; }

    /**
     * @brief 激活机器人（上电、设置模式等）
     * @return true=激活成功，false=激活失败
     */
    bool activate();
    
    /**
     * @brief 停用机器人（停止运动、断电等）
     */
    void deactivate();

    /**
     * @brief 读取当前关节位置
     * @return 6 个关节的角度数组（弧度）
     */
    std::array<double, 6> getJointPositions();
    virtual bool readJointPositions(std::array<double, 6>& positions);
    virtual bool manualReady(std::string& message);
    virtual bool enableManualControl(std::string& message);
    virtual rokae::PowerState getPowerState();
    virtual bool manualJointMove(std::size_t index, double delta, double speed,
                         std::array<double, 6>& target, std::string& message);
    virtual bool manualMoveTarget(bool cartesian, const std::array<double, 6>& target, double speed,
                                  const std::function<bool()>& can_start, std::string& message);
    virtual bool readCartesianPose(std::array<double, 6>& pose);
    virtual bool manualCartesianMove(unsigned axis, unsigned frame, double delta,
                                    double linear_speed, double angular_speed,
                                    std::array<double, 6>& target, std::string& message);
    // Read-only preflight: never resets, appends, starts, or stops a motion.
    bool previewManualCartesian(unsigned axis, unsigned frame, double delta,
                               double linear_speed, double angular_speed,
                               std::array<double, 6>& target, std::string& message);
    virtual bool stopManualMotion(std::string& message);
    
    /**
     * @brief 读取当前笛卡尔位置
     * @return 6 个笛卡尔坐标系数据 （x, y, z, rx, ry, rz）
     */
    std::array<double, 6> getPosturePositions();

    /**
     * @brief 发送关节空间运动命令
     * @param joints 6 个关节的目标角度（弧度）
     * @return true=命令发送成功，false=发送失败
     */
    bool sendJointCommand(const std::array<double, 6>& joints);
    
    /**
     * @brief 发送笛卡尔空间运动命令
     * @param points 路径点数组，每个点包含 {x, y, z, rx, ry, rz}
     * @param move_type 运动类型："joint" 或 "linear"
     * @param speed 运动速度（mm/s）
     * @return true=命令发送成功，false=发送失败
     */
    virtual bool sendCartesianCommand(const std::vector<std::array<double, 6>>& points,
                              const std::string& move_type, double speed);
    
    /**
     * @brief 等待运动完成
     * @param timeout_ms 超时时间（毫秒）
     * @param cartesian_target 给出时，空闲状态还需通过实际末端到位检查
     * @return true=运动完成，false=超时或出错
     */
    virtual bool waitForMotionComplete(int timeout_ms = 10000,
                               const std::array<double, 6>* cartesian_target = nullptr);
    
    /**
     * @brief 检查是否有运动正在执行
     * @return true=有运动正在执行，false=空闲
     */
    bool isMotionExecuting() const { return nrt_executing_; }
    
    /**
     * @brief 获取当前运动命令 ID
     */
    const std::string& getCurrentCommandId() const { return current_cmd_id_; }

    virtual rokae::OperationState GetRobotState();

private:
    bool queueManualJointTarget(const std::array<double, 6>& target, double speed,
                                std::string& message, const std::function<bool()>& can_start = {});
    bool prepareManualCartesian(unsigned axis, unsigned frame, double delta,
                               double linear_speed, double angular_speed,
                               std::array<double,6>& target, std::string& message, bool execute);
    /**
     * @brief 非实时模式发送关节命令
     * @param joints 6 个关节的目标角度（弧度）
     * @return true=命令发送成功，false=发送失败
     */
    bool sendNrtJointCommand(const std::array<double, 6>& joints);
    
    /**
     * @brief 非实时模式发送笛卡尔命令
     * @param points 路径点数组
     * @param move_type 运动类型
     * @param speed 运动速度
     * @return true=命令发送成功，false=发送失败
     */
    bool sendNrtCartesianCommand(const std::vector<std::array<double, 6>>& points,
                                  const std::string& move_type, double speed);

    AgvConfig config_;
    
    std::shared_ptr<rokae::RtMotionControlCobot<6>> rt_controller_;
    
    std::atomic<bool> is_connected_{false};
    std::atomic<bool> is_rt_mode_{false};
    std::atomic<bool> nrt_executing_{false};
    bool manual_pending_ = false;
    bool manual_control_activated_ = false;
    std::array<double, 6> manual_target_{};
    bool manual_cartesian_pending_ = false;
    std::array<double, 6> manual_pose_target_{};
    std::string current_cmd_id_;
    
   
    std::mutex mutex_;
    
    // RT 模式回调初始化标志
    int callback_init_ = 0;
    
    // 存储当前关节命令（用于 RT 模式）
    std::array<double, 6> joint_commands_{};
    std::mutex command_mutex_;
};

} // namespace agv_hardware
