#include "agv_hardware/agv_hardware.hpp"
#include "agv_hardware/self_check_manager.hpp"
#include <chrono>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace agv_hardware {

hardware_interface::CallbackReturn AgvHardwareInterface::on_init
    (const hardware_interface::HardwareInfo & info)
{
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = info;
    
    config_ = AgvConfig();
    std::string config_error;
    if (!loadChassisConfig(info.hardware_parameters, config_, config_error))
    {
        RCLCPP_ERROR(rclcpp::get_logger("AgvHardware"), "%s", config_error.c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }
    robot_controller_ = std::make_unique<RobotController>(config_);
    
    agv_ = createChassis();
    if (!agv_) return hardware_interface::CallbackReturn::ERROR;

    // ==================== 初始化 ROS 2 话题接口 ====================
    cmd_node_ = std::make_shared<rclcpp::Node>("agv_hardware_topic_node");

    // 初始化 TF
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(cmd_node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 1. 状态发布者
    joint_state_pub_ = cmd_node_->create_publisher<std_msgs::msg::Float64MultiArray>("arm_joint_states", 10);
    cartesian_pose_pub_ = cmd_node_->create_publisher<std_msgs::msg::Float64MultiArray>("arm_cartesian_pose", 10);
    click_point_pub_ = cmd_node_->create_publisher<geometry_msgs::msg::PointStamped>("/click_point", 10);
    arm_state_pub_ = cmd_node_->create_publisher<std_msgs::msg::Int32>("arm_operation_state", 10);
    manual_feedback_pub_ = cmd_node_->create_publisher<sensor_msgs::msg::JointState>(
        "/arm2_manual/joint_states", rclcpp::SensorDataQoS());
    manual_power_pub_ = cmd_node_->create_publisher<std_msgs::msg::Int32>("/arm2_manual/power_state", 1);
    manual_pose_pub_ = cmd_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/arm2_manual/tcp_pose", rclcpp::SensorDataQoS());
    manual_enable_srv_ = cmd_node_->create_service<std_srvs::srv::SetBool>(
        "/arm2_manual/enable", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                                    std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            try {
                if (!accept_commands_.load() || !arm_active_) {
                    res->message = "机械臂硬件未激活"; return;
                }
                if (req->data) {
                    res->success = robot_controller_->enableManualControl(res->message);
                    if (res->success) {
                        manual_mode_.store(true);
                        manual_heartbeat_ = std::chrono::steady_clock::now();
                        res->message = "手动控制已使能，其他机械臂命令入口暂时关闭";
                    }
                } else {
                    res->success = !manual_mode_.load() || robot_controller_->stopManualMotion(res->message);
                    if (res->success) manual_mode_.store(false);
                }
            } catch (const std::exception& e) { res->success = false; res->message = e.what(); }
        });
    manual_jog_srv_ = cmd_node_->create_service<arm_manual_interfaces::srv::JogJoint>(
        "/arm2_manual/jog", [this](const std::shared_ptr<arm_manual_interfaces::srv::JogJoint::Request> req,
                                 std::shared_ptr<arm_manual_interfaces::srv::JogJoint::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            try {
                if (!accept_commands_.load() || !manual_mode_.load() ||
                    std::chrono::steady_clock::now() - manual_heartbeat_ > std::chrono::seconds(1)) {
                    res->message = "手动控制未使能或控制端心跳已超时"; return;
                }
                res->success = robot_controller_->manualJointMove(req->joint_index, req->delta_radians,
                    req->speed_scale, res->target_positions, res->message);
            } catch (const std::exception& e) { res->success = false; res->message = e.what(); }
        });
    manual_target_srv_ = cmd_node_->create_service<arm_manual_interfaces::srv::MoveTarget>(
        "/arm2_manual/move_target", [this](const std::shared_ptr<arm_manual_interfaces::srv::MoveTarget::Request> req,
                                           std::shared_ptr<arm_manual_interfaces::srv::MoveTarget::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            const auto can_start = [this]() {
                return accept_commands_.load() && arm_active_ && manual_mode_.load() &&
                    std::chrono::steady_clock::now() - manual_heartbeat_ <= std::chrono::seconds(1);
            };
            try {
                if (!can_start()) { res->message = "手动控制未使能或心跳超时"; return; }
                res->success = robot_controller_->manualMoveTarget(req->cartesian, req->target,
                    req->speed_scale, can_start, res->message);
                if (res->success) res->target = req->target;
            } catch (const std::exception& e) { res->success = false; res->message = e.what(); }
        });
    manual_cartesian_srv_ = cmd_node_->create_service<arm_manual_interfaces::srv::JogCartesian>(
        "/arm2_manual/cartesian", [this](const std::shared_ptr<arm_manual_interfaces::srv::JogCartesian::Request> req,
                                       std::shared_ptr<arm_manual_interfaces::srv::JogCartesian::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            try {
                if (!accept_commands_.load() || !manual_mode_.load() ||
                    std::chrono::steady_clock::now()-manual_heartbeat_>std::chrono::seconds(1)) {
                    res->message="手动控制未使能或心跳超时"; return;
                }
                res->success=robot_controller_->manualCartesianMove(req->axis,req->frame,req->delta,
                    req->linear_speed_m_s,req->angular_speed_rad_s,res->target_pose,res->message);
                if (!res->success) RCLCPP_WARN(cmd_node_->get_logger(), "笛卡尔请求被拒绝: %s", res->message.c_str());
            } catch (const std::exception& e) { res->success=false; res->message=e.what(); }
        });
    manual_cartesian_preview_srv_ = cmd_node_->create_service<arm_manual_interfaces::srv::JogCartesian>(
        "/arm2_manual/cartesian_preview", [this](const std::shared_ptr<arm_manual_interfaces::srv::JogCartesian::Request> req,
                                               std::shared_ptr<arm_manual_interfaces::srv::JogCartesian::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            try {
                if (!accept_commands_.load() || !arm_active_) { res->message="机械臂硬件未激活"; return; }
                res->success=robot_controller_->previewManualCartesian(req->axis,req->frame,req->delta,
                    req->linear_speed_m_s,req->angular_speed_rad_s,res->target_pose,res->message);
                if (!res->success) RCLCPP_WARN(cmd_node_->get_logger(), "笛卡尔请求被拒绝: %s", res->message.c_str());
            } catch (const std::exception& e) { res->success=false; res->message=e.what(); }
        });
    manual_logs_srv_ = cmd_node_->create_service<std_srvs::srv::Trigger>(
        "/arm2_manual/controller_logs", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                            std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            if (!arm_active_) { res->message="机械臂硬件未激活"; return; }
            std::error_code error;
            const auto entries=robot_controller_->robot_->queryControllerLog(10,{},error);
            res->success=!error;
            if (error) res->message=error.message();
            for (const auto& entry:entries) res->message+=entry.timestamp+" #"+std::to_string(entry.id)+" "+entry.content+" "+entry.repair+"\n";
        });
    manual_stop_srv_ = cmd_node_->create_service<std_srvs::srv::Trigger>(
        "/arm2_manual/stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                  std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            std::lock_guard<std::mutex> lock(io_mutex_);
            try {
                if (!manual_mode_.load()) { res->message = "当前没有手动控制权"; return; }
                res->success = robot_controller_->stopManualMotion(res->message);
            } catch (const std::exception& e) { res->success = false; res->message = e.what(); }
        });
    manual_heartbeat_sub_ = cmd_node_->create_subscription<std_msgs::msg::Empty>(
        "/arm2_manual/heartbeat", 1, [this](const std_msgs::msg::Empty::SharedPtr) {
            manual_heartbeat_ = std::chrono::steady_clock::now();
        });
    manual_watchdog_ = cmd_node_->create_wall_timer(std::chrono::milliseconds(200), [this]() {
        if (!manual_mode_.load() ||
            std::chrono::steady_clock::now() - manual_heartbeat_ <= std::chrono::seconds(1)) return;
        std::lock_guard<std::mutex> lock(io_mutex_);
        std::string message;
        try {
            if (robot_controller_->stopManualMotion(message)) manual_mode_.store(false);
            RCLCPP_WARN(cmd_node_->get_logger(), "手动控制心跳超时: %s", message.c_str());
        } catch (const std::exception& e) { RCLCPP_ERROR(cmd_node_->get_logger(), "%s", e.what()); }
    });

    // 2. 关节指令订阅者
    joint_cmd_sub_ = cmd_node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "cmd_arm_joint", 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() == 6) {
                std::array<double, 6> target;
                std::copy(msg->data.begin(), msg->data.end(), target.begin());
                std::lock_guard<std::mutex> lock(io_mutex_);
                if (manual_mode_.load() || config_.manual_start_unpowered) return;
                RCLCPP_INFO(cmd_node_->get_logger(), "收到关节指令，正在下发...");
                robot_controller_->sendJointCommand(target);
            }
        });

    // 3. 笛卡尔指令订阅者
    cartesian_cmd_sub_ = cmd_node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        "cmd_arm_cartesian", 10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() == 6) {
                RCLCPP_INFO(cmd_node_->get_logger(), "收到笛卡尔指令，正在下发...");
                std::array<double, 6> p;
                std::copy(msg->data.begin(), msg->data.end(), p.begin());
                std::vector<std::array<double, 6>> points = {p};
                std::lock_guard<std::mutex> lock(io_mutex_);
                if (manual_mode_.load() || config_.manual_start_unpowered) return;
                RCLCPP_INFO(cmd_node_->get_logger(), 
                    "内容: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                    p[0], p[1], p[2], p[3], p[4], p[5]);
                robot_controller_->sendCartesianCommand(points, "linear", 100.0);
                // robot_controller_->robot_->moveReset( robot_controller_->ec_);
              
            }
        });

    // 4. 轨迹路径订阅者 (PoseArray)
    cartesian_path_status_pub_ = cmd_node_->create_publisher<std_msgs::msg::String>(
        "/arm2_path/status", 10);
    const auto execute_path = [this](const geometry_msgs::msg::PoseArray* msg,
                                    const std::array<double, 6>* checked_start) {
            std::size_t completed_points = 0;
            const auto report = [this, &msg, &completed_points](const char* state, const std::string& detail) {
                std_msgs::msg::String status;
                status.data = std::to_string(msg->header.stamp.sec) + ":" +
                    std::to_string(msg->header.stamp.nanosec) + "|" + state + "|" +
                    std::to_string(completed_points) + "|" + detail;
                cartesian_path_status_pub_->publish(status);
            };
            if (msg->poses.empty()) {
                report("failed", "轨迹为空");
                return;
            }
            if (msg->header.frame_id != "arm2_cartesionbase_link") {
                RCLCPP_ERROR(cmd_node_->get_logger(), "拒绝笛卡尔路径，基座坐标系不匹配: %s",
                             msg->header.frame_id.c_str());
                report("failed", "轨迹基座坐标系不匹配");
                return;
            }

            RCLCPP_INFO(cmd_node_->get_logger(), "收到路径规划轨迹，点数: %zu (frame: %s)", 
                msg->poses.size(), msg->header.frame_id.c_str());

            std::vector<std::array<double, 6>> cartesian_path;
            cartesian_path.reserve(msg->poses.size());
            for (const auto& pose : msg->poses) {
                // 直接使用位置（米）和四元数，转换为欧拉角
                tf2::Quaternion q(
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w);
                if (!std::isfinite(q.length2()) || q.length2() < 1e-12 ||
                    !std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
                    !std::isfinite(pose.position.z)) {
                    RCLCPP_ERROR(cmd_node_->get_logger(), "拒绝笛卡尔路径，第 %zu 个位姿无效",
                                 cartesian_path.size() + 1);
                    report("failed", "轨迹含无效位姿");
                    return;
                }
                q.normalize();
                double rx, ry, rz;
                tf2::Matrix3x3(q).getRPY(rx, ry, rz);

                std::array<double, 6> p = {
                    pose.position.x,
                    pose.position.y,
                    pose.position.z ,
                    rx, ry, rz
                };
                cartesian_path.push_back(p);
            }

            std::lock_guard<std::mutex> lock(io_mutex_);
            if (!accept_commands_.load() || !arm_active_ || manual_mode_.load() ||
                (config_.manual_start_unpowered && !checked_start)) {
                RCLCPP_WARN(cmd_node_->get_logger(), "机械臂未处于路径执行模式，已忽略本条路径");
                report("failed", "机械臂未处于路径执行模式");
                return;
            }
            if (checked_start) {
                const auto stamp = msg->header.stamp;
                const auto stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
                const auto age_ns = cmd_node_->now().nanoseconds() - stamp_ns;
                if (stamp_ns <= last_shared_path_stamp_ns_ || age_ns < 0 || age_ns > 1000000000LL) {
                    report("failed", "路径指令已过期或已经执行");
                    return;
                }
                std::array<double, 6> actual;
                if (config_.rt_mode ||
                    robot_controller_->getPowerState() != rokae::PowerState::on ||
                    robot_controller_->GetRobotState() != rokae::OperationState::idle ||
                    !robot_controller_->readJointPositions(actual)) {
                    report("failed", "机械臂未上电、未停稳或缺少关节反馈");
                    return;
                }
                constexpr double start_tolerance_rad = 0.017453292519943295;  // 1 degree
                for (size_t i = 0; i < actual.size(); ++i) {
                    if (!std::isfinite((*checked_start)[i]) || !std::isfinite(actual[i]) ||
                        std::abs(actual[i] - (*checked_start)[i]) > start_tolerance_rad) {
                        report("failed", "当前关节位置与规划起点不符，请重新规划");
                        return;
                    }
                }
                last_shared_path_stamp_ns_ = stamp_ns;
            }
            // Manual enable sets the SDK online multiplier to 1. Preserve the scan
            // speed used by the dedicated driver, which applies speed_ratio online.
            const double speed = checked_start ? 100.0 * config_.speed_ratio : 100.0;
            report("executing", "驱动已接收轨迹，共 " + std::to_string(cartesian_path.size()) + " 点");
            RCLCPP_INFO(cmd_node_->get_logger(), "下发整条规划轨迹，共 %zu 个点", cartesian_path.size());
            for (std::size_t i = 0; i < cartesian_path.size(); ++i) {
                const auto& point = cartesian_path[i];
                if (!accept_commands_.load() || robot_controller_->getPowerState() != rokae::PowerState::on ||
                    robot_controller_->GetRobotState() != rokae::OperationState::idle) {
                    RCLCPP_ERROR(cmd_node_->get_logger(), "第 %zu 个路径点前机械臂未就绪，停止下发", i + 1);
                    report("failed", "机械臂未就绪，未下发第 " + std::to_string(i + 1) + " 点");
                    return;
                }
                if (!robot_controller_->sendCartesianCommand({point}, "linear", speed)) {
                    RCLCPP_ERROR(cmd_node_->get_logger(), "第 %zu 个路径点发送失败，停止下发", i + 1);
                    report("failed", "第 " + std::to_string(i + 1) + " 点发送失败");
                    return;
                }
                if (!robot_controller_->waitForMotionComplete(30000, &point)) {
                    RCLCPP_ERROR(cmd_node_->get_logger(), "第 %zu 个路径点未确认到位，停止下发", i + 1);
                    report("failed", "第 " + std::to_string(i + 1) + " 点未确认到位");
                    return;
                }
                completed_points = i + 1;
                report("progress", "路径点已到位");
            }
            RCLCPP_INFO(cmd_node_->get_logger(), "笛卡尔路径执行完成，共 %zu 个点", cartesian_path.size());
            report("completed", "机械臂已完成 " + std::to_string(cartesian_path.size()) + " 个路径点");
    };
    if (config_.enable_shared_scan) {
        shared_path_sub_ = cmd_node_->create_subscription<arm_manual_interfaces::msg::CheckedPath>(
            "/arm2_path/execute_checked", 1,
            [execute_path](const arm_manual_interfaces::msg::CheckedPath::SharedPtr msg) {
                execute_path(&msg->trajectory, &msg->start_joints_rad);
            });
    } else {
        cartesian_path_sub_ = cmd_node_->create_subscription<geometry_msgs::msg::PoseArray>(
            "/path_planner/cartesian_path", 10,
            [execute_path](const geometry_msgs::msg::PoseArray::SharedPtr msg) {
                execute_path(msg.get(), nullptr);
            });
    }
    
    
    return hardware_interface::CallbackReturn::SUCCESS;
}

AgvHardwareInterface::~AgvHardwareInterface()
{
    cleanupResources();
}

std::unique_ptr<AGVRobotMove> AgvHardwareInterface::createChassis()
{
    return std::make_unique<AGVRobotMove>();
}
bool AgvHardwareInterface::connectArm()
{
    return robot_controller_ && robot_controller_->connect();
}
bool AgvHardwareInterface::activateArm()
{
    return robot_controller_ && robot_controller_->activate();
}
void AgvHardwareInterface::deactivateArm()
{
    if (robot_controller_)
        robot_controller_->deactivate();
}
void AgvHardwareInterface::disconnectArm()
{
    if (robot_controller_)
        robot_controller_->disconnect();
}

bool AgvHardwareInterface::configureChassis()
{
    if (config_.external_navigation) return true;
    std::lock_guard<std::mutex> lock(chassis_mutex_);
    if (!agv_)
        return false;
    AGVRobotMove::InitOptions options;
    options.set_do = config_.agv_init_set_do;
    options.do_id = config_.agv_init_do_id;
    options.do_status = config_.agv_init_do_status;
    options.relocate = config_.agv_init_relocate;
    return agv_->setSpeedLimits(config_.agv_max_linear_speed, config_.agv_max_angular_speed) &&
           agv_->setInitOptions(options) && agv_->init(config_.chassis_ip);
}

void AgvHardwareInterface::startCommandProcessing()
{
    // 停止后的ASIO对象不复用，每轮激活都创建新的包装实例。
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (!config_.manual_start_unpowered) {
        ws_client_ = std::make_unique<agv_protocol::WebSocketClientWrapper>(
            config_.server_uri, config_.reconnect_interval_ms);
        ws_server_ =
            std::make_unique<agv_protocol::WebSocketServerWrapper>(config_.local_server_port);
        ws_client_->setMessageHandler([this](const std::string& message)
                                      { handleCommand(message); });
        }
    }
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(cmd_node_);
    executor_running_.store(true);
    executor_thread_ = std::make_unique<std::thread>(
        [this]()
        {
            try
            {
                // 有界等待同时覆盖刚启动就停用的情况，避免cancel先于spin发生而遗留线程。
                while (executor_running_.load() && rclcpp::ok())
                    executor_->spin_once(std::chrono::milliseconds(50));
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(rclcpp::get_logger("AgvHardware"), "Executor异常: %s", e.what());
            }
        });
    if (ws_server_) ws_server_->start();
    if (ws_client_) ws_client_->start();
}

void AgvHardwareInterface::stopCommandProcessing()
{
    accept_commands_.store(false);
    manual_mode_.store(false);
    // join时不持有底盘锁，以便在途命令能够完成。
    if (ws_client_)
        ws_client_->stop();
    if (ws_server_)
        ws_server_->stop();
    executor_running_.store(false);
    if (executor_)
        executor_->cancel();
    if (executor_thread_ && executor_thread_->joinable())
        executor_thread_->join();
    executor_thread_.reset();
    if (executor_ && cmd_node_)
        executor_->remove_node(cmd_node_);
    executor_.reset();

    {
        std::lock_guard<std::mutex> lock(chassis_mutex_); // 等待其他在途底盘调用完成。
    }
    std::lock_guard<std::mutex> lock(io_mutex_);
    enable_status_report_ = false;
    ws_client_.reset();
    ws_server_.reset();
}

void AgvHardwareInterface::cleanupResources()
{
    stopCommandProcessing();
    if (arm_active_)
    {
        deactivateArm();
        arm_active_ = false;
    }
    {
        std::lock_guard<std::mutex> lock(chassis_mutex_);
        if (agv_)
        {
            agv_->cancelPendingOperations();
            agv_->moveshutdown();
        }
    }
    disconnectArm();
    configured_ = false;
}

hardware_interface::CallbackReturn
AgvHardwareInterface::on_configure(const rclcpp_lifecycle::State&)
{
    if (accept_commands_.load())
        return hardware_interface::CallbackReturn::ERROR;
    cleanupResources();
    try
    {
        if (!configureChassis() || !connectArm())
        {
            cleanupResources();
            return hardware_interface::CallbackReturn::ERROR;
        }
        configured_ = true;
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("AgvHardware"), "配置失败: %s", e.what());
        cleanupResources();
        return hardware_interface::CallbackReturn::ERROR;
    }
}

hardware_interface::CallbackReturn AgvHardwareInterface::on_activate(const rclcpp_lifecycle::State&)
{
    if (!configured_ || accept_commands_.load())
        return hardware_interface::CallbackReturn::ERROR;
    try
    {
        // 进入激活尝试后即纳入回滚，activateArm抛异常也要撤销可能已完成的部分动作。
        arm_active_ = true;
        if (!activateArm())
        {
            deactivateArm();
            arm_active_ = false;
            return hardware_interface::CallbackReturn::ERROR;
        }
        joint_positions_ = robot_controller_->getJointPositions();
        startCommandProcessing();
        accept_commands_.store(true);
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("AgvHardware"), "激活失败: %s", e.what());
        on_deactivate(rclcpp_lifecycle::State());
        return hardware_interface::CallbackReturn::ERROR;
    }
}

hardware_interface::CallbackReturn
AgvHardwareInterface::on_deactivate(const rclcpp_lifecycle::State&)
{
    stopCommandProcessing();
    if (arm_active_)
    {
        deactivateArm();
        arm_active_ = false;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AgvHardwareInterface::on_cleanup(const rclcpp_lifecycle::State&)
{
    cleanupResources();
    return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn AgvHardwareInterface::on_shutdown(const rclcpp_lifecycle::State&)
{
    cleanupResources();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type AgvHardwareInterface::read(const rclcpp::Time& /*time*/,
                                                           const rclcpp::Duration& /*period*/)
{
    // 1. 更新硬件状态
    bool feedback_valid = false;
    bool pose_valid = false;
    auto operation_state = rokae::OperationState::unknown;
    auto power_state = rokae::PowerState::unknown;
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        feedback_valid = robot_controller_->readJointPositions(joint_positions_);
        pose_valid = robot_controller_->readCartesianPose(posture_positions_);
        operation_state = robot_controller_->GetRobotState();
        power_state = robot_controller_->getPowerState();
    }
    if (feedback_valid && manual_feedback_pub_) {
        sensor_msgs::msg::JointState feedback;
        feedback.header.stamp = cmd_node_->now();
        feedback.name = {"arm2_joint1", "arm2_joint2", "arm2_joint3", "arm2_joint4", "arm2_joint5", "arm2_joint6"};
        feedback.position.assign(joint_positions_.begin(), joint_positions_.end());
        manual_feedback_pub_->publish(feedback);
    }
    if (manual_power_pub_) {
        std_msgs::msg::Int32 power;
        power.data = static_cast<int>(power_state);
        manual_power_pub_->publish(power);
    }
    if (pose_valid && manual_pose_pub_) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp=cmd_node_->now();
        pose.header.frame_id="sdk_reference";
        pose.pose.position.x=posture_positions_[0];
        pose.pose.position.y=posture_positions_[1];
        pose.pose.position.z=posture_positions_[2];
        tf2::Quaternion rotation;
        rotation.setRPY(posture_positions_[3],posture_positions_[4],posture_positions_[5]);
        pose.pose.orientation.x=rotation.x(); pose.pose.orientation.y=rotation.y();
        pose.pose.orientation.z=rotation.z(); pose.pose.orientation.w=rotation.w();
        manual_pose_pub_->publish(pose);
    }
    
    // 3. 实时发布到 ROS 2 话题 (无论网络状态如何)
    if (joint_state_pub_) {
        auto j_msg = std_msgs::msg::Float64MultiArray();
        j_msg.data.assign(joint_positions_.begin(), joint_positions_.end());
        joint_state_pub_->publish(j_msg);
    }
    if (cartesian_pose_pub_) {
        auto p_msg = std_msgs::msg::Float64MultiArray();
        p_msg.data.assign(posture_positions_.begin(), posture_positions_.end());
        cartesian_pose_pub_->publish(p_msg);
    }

    // 发布机械臂操作状态
    if (arm_state_pub_) {
        auto state_msg = std_msgs::msg::Int32();
        state_msg.data = static_cast<int32_t>(operation_state);
        arm_state_pub_->publish(state_msg);
    }

    // 4. WebSocket对象与生命周期切换同步，避免停用时释放仍被read使用的对象。
    {
        std::lock_guard<std::mutex> lock(io_mutex_);
        if (!ws_client_ || !ws_client_->isConnected()) {
            enable_status_report_ = false;
        }

        if (enable_status_report_) {
            // std::cerr << "[WSClient] 开始上报：" << std::endl;
            static int report_skip = 0;            // 静态计数器，跨调用保持
            const int SKIP_COUNT = 50;             // 每10次read上报一次，可自行调整

            if (++report_skip >= SKIP_COUNT) {
                report_skip = 0;                   // 重置计数器

                try {
                    const std::string robot_id = "mobile_dual_arm_robot";
                    ws_client_->send(command_parser_.buildStatusMessage(joint_positions_, robot_id));
                    ws_client_->send(command_parser_.buildPosturePositionsMessage(posture_positions_, robot_id));
                } catch (const std::exception& e) {
                    std::cerr << "[AgvHardware] 状态上报异常: " << e.what() << std::endl;
                }
            }
        }

    }
    set_state("arm2_joint1/position", joint_positions_[0]);
    set_state("arm2_joint2/position", joint_positions_[1]);
    set_state("arm2_joint3/position", joint_positions_[2]);
    set_state("arm2_joint4/position", joint_positions_[3]);
    set_state("arm2_joint5/position", joint_positions_[4]);
    set_state("arm2_joint6/position", joint_positions_[5]);
    
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type AgvHardwareInterface::write(
    const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    // 实时控制模式
    if (config_.rt_mode) {
        std::lock_guard<std::mutex> lock(io_mutex_);
        robot_controller_->sendJointCommand(joint_commands_);
    }
    return hardware_interface::return_type::OK;
}

void AgvHardwareInterface::handleCommand(const std::string& json_str)
{
    if (!accept_commands_.load()) return;
    auto cmd_opt = command_parser_.parse(json_str);
    if (!cmd_opt) return;
    
    const auto& cmd = *cmd_opt;
    std::cout << "[AgvHardware] 收到 " << cmd.header.msg_type << " 指令 (ID: " << cmd.header.robot_id << ")" << std::endl;

    // 1. 处理检查/自检指令
    if (cmd.header.msg_type == "check") {
        std::cout << "[AgvHardware] 开始执行系统自检..." << std::endl;
        std::vector<std::pair<std::string, bool>> devices;
        
        // 调用自检管理器进行真实检测
        for (const auto& dev : cmd.check_devices) {
            bool is_ok = SelfCheckManager::doCheck(dev, robot_controller_.get());
            devices.push_back({dev, is_ok});
            std::cout << "  - 设备 [" << dev << "]: " << (is_ok ? "正常" : "异常") << std::endl;
        }
        
        ws_client_->send(command_parser_.buildCheckResponse(devices));
        
        std::lock_guard<std::mutex> lock(io_mutex_);
        enable_status_report_ = true;
        return;
    }

    // 2. 处理急停
    if (cmd.emergency_stop) {
        std::cout << "[AgvHardware] 触发急停" << std::endl;
        {
            std::lock_guard<std::mutex> lock(io_mutex_);
            manual_mode_.store(false);
            robot_controller_->deactivate();
        }
        ws_client_->send(command_parser_.buildCommandResponse("system", "emergency_stop", true));
        return;
    }

    // 3. 处理机械臂控制
    for (const auto& arm_cmd : cmd.arm_commands) {
        if (arm_cmd.arm_id != "left_arm") {
            std::cout << "[AgvHardware] 暂不支持 " << arm_cmd.arm_id << "，跳过" << std::endl;
            continue;
        }

        bool success = true;
        std::unique_lock<std::mutex> arm_lock(io_mutex_);
        if (manual_mode_.load() || config_.manual_start_unpowered) {
            ws_client_->send(command_parser_.buildCommandResponse(arm_cmd.arm_id, arm_cmd.command, false));
            continue;
        }
        if (arm_cmd.is_joint_command) {
            if (config_.rt_mode) {
                joint_commands_ = arm_cmd.parameters;
            } else {
                robot_controller_->sendJointCommand(arm_cmd.parameters);
            }
        } else {
            if (config_.rt_mode) {
                std::cerr << "[AgvHardware] 实时模式不支持笛卡尔控制" << std::endl;
                success = false;
            } else {
                std::vector<std::array<double, 6>> points = {arm_cmd.parameters};
                std::string move_type = (arm_cmd.command == "cartesian_move") ? "linear" : "joint";
                robot_controller_->sendCartesianCommand(points, move_type, arm_cmd.speed * 10.0);
            }
        }
        arm_lock.unlock();

        // 等待非实时运动完成并反馈
        // if (success && cmd.header.msg_type == "command" && !config_.rt_mode) {
        //     robot_controller_->waitForMotionComplete();
        // }

        ws_client_->send(command_parser_.buildCommandResponse(arm_cmd.arm_id, arm_cmd.command, success));
    }

    // 4. 处理相机控制 (如点击点发布)
    if (cmd.has_camera_command) {
        if (cmd.camera_cmd.command == "image_pos") {
            auto msg = geometry_msgs::msg::PointStamped();
            msg.header.stamp = cmd_node_->get_clock()->now();
            msg.header.frame_id = "camera_color_optical_frame";
            msg.point.x = cmd.camera_cmd.x;
            msg.point.y = cmd.camera_cmd.y;
            msg.point.z = 0.0;
            
            click_point_pub_->publish(msg);
            RCLCPP_INFO(cmd_node_->get_logger(), "发布点击点: (%.2f, %.2f) 到 /click_point", msg.point.x, msg.point.y);
        }
    }

    // 5. 处理底盘控制
    if (cmd.has_chassis_command && !config_.external_navigation) {
        std::lock_guard<std::mutex> lock(chassis_mutex_);
        if (!accept_commands_.load() || !agv_) return;
        double vx = cmd.chassis_velocity[0];
        double vy = cmd.chassis_velocity[1];
        double wz = cmd.chassis_velocity[2];
        agv_->setVelocity(vx, vy, wz);
    }
}


} // namespace agv_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    agv_hardware::AgvHardwareInterface,
    hardware_interface::SystemInterface)
