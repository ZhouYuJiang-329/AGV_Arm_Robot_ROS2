#include "agv_hardware/agv_hardware.hpp"
#include "agv_hardware/manual_joint_limits.hpp"
#include "agv_hardware/manual_cartesian.hpp"
#include <stdexcept>
#include <thread>
#include <iostream>

using namespace std::chrono_literals;
using Return = hardware_interface::CallbackReturn;
void check(bool value) { if (!value) throw std::runtime_error("manual hardware service test failed"); }
class FakeArm : public agv_hardware::RobotController {
public:
    FakeArm() : RobotController(agv_hardware::AgvConfig()) {}
    std::array<double,6> position{};
    bool moving = false;
    std::atomic<int> moves{0}, stops{0}, scan_points{0};
    std::atomic<double> scan_speed{0.0};
    rokae::PowerState getPowerState() override { return rokae::PowerState::on; }
    rokae::OperationState GetRobotState() override { return rokae::OperationState::idle; }
    bool sendCartesianCommand(const std::vector<std::array<double, 6>>& points,
                              const std::string&, double speed) override {
        scan_points += static_cast<int>(points.size());
        scan_speed = speed;
        return true;
    }
    bool waitForMotionComplete(int, const std::array<double, 6>*) override { return true; }
    bool readJointPositions(std::array<double,6>& out) override { out = position; return true; }
    bool manualReady(std::string&) override { return !moving; }
    bool enableManualControl(std::string& message) override { return manualReady(message); }
    bool manualJointMove(std::size_t index, double delta, double speed,
                         std::array<double,6>& target, std::string& message) override {
        if (moving || !agv_hardware::manualJointTarget(position,index,delta,speed,target,message)) return false;
        position=target; moving=true; ++moves; return true;
    }
    bool manualCartesianMove(unsigned axis, unsigned frame, double delta, double speed, double omega,
                             std::array<double,6>& target, std::string& message) override {
        if (moving || !agv_hardware::manualCartesianTarget({},Eigen::Matrix3d::Identity(),
                axis,frame,delta,speed,omega,target,message)) return false;
        moving=true; ++moves; return true;
    }
    bool manualMoveTarget(bool, const std::array<double, 6>& target, double,
                          const std::function<bool()>& can_start, std::string&) override {
        if (moving || !can_start()) return false;
        position = target; moving = true; ++moves; return true;
    }
    bool stopManualMotion(std::string&) override { moving=false; ++stops; return true; }
};
namespace agv_hardware {
struct HardwareTestAccess {
    static FakeArm* configure(AgvHardwareInterface& h) {
        h.config_.server_uri="ws://127.0.0.1:1";
        h.config_.local_server_port=0;
        h.config_.reconnect_interval_ms=10;
        auto fake=std::make_unique<FakeArm>(); auto p=fake.get();
        h.robot_controller_=std::move(fake); return p;
    }
    static bool manual(AgvHardwareInterface& h) { return h.manual_mode_.load(); }
};
}
class FakeHardware : public agv_hardware::AgvHardwareInterface {
    bool connectArm() override { return true; }
    bool activateArm() override { return true; }
    void deactivateArm() override {}
    void disconnectArm() override {}
};
template<class Service>
auto call(const rclcpp::Node::SharedPtr& node, const std::shared_ptr<rclcpp::Client<Service>>& client,
          std::shared_ptr<typename Service::Request> request) {
    check(client->wait_for_service(2s)); auto future=client->async_send_request(request);
    check(rclcpp::spin_until_future_complete(node,future,2s)==rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
}
int main(int argc,char** argv) {
    rclcpp::init(argc,argv); int result=0;
    try {
        FakeHardware hardware;
        hardware_interface::HardwareInfo info; info.name="manual_test"; info.type="system";
        info.hardware_parameters={{"external_navigation","true"}, {"manual_start_unpowered","true"},
                                  {"enable_shared_scan","true"}};
        check(hardware.on_init(info)==Return::SUCCESS);
        auto fake=agv_hardware::HardwareTestAccess::configure(hardware);
        rclcpp_lifecycle::State state;
        check(hardware.on_configure(state)==Return::SUCCESS);
        check(hardware.on_activate(state)==Return::SUCCESS);
        auto node=std::make_shared<rclcpp::Node>("manual_service_test_client");
        auto enable=node->create_client<std_srvs::srv::SetBool>("/arm2_manual/enable");
        auto jog=node->create_client<arm_manual_interfaces::srv::JogJoint>("/arm2_manual/jog");
        auto cart=node->create_client<arm_manual_interfaces::srv::JogCartesian>("/arm2_manual/cartesian");
        auto move=node->create_client<arm_manual_interfaces::srv::MoveTarget>("/arm2_manual/move_target");
        auto scan = node->create_publisher<arm_manual_interfaces::msg::CheckedPath>(
            "/arm2_path/execute_checked", 1);
        std::string outcome;
        auto status = node->create_subscription<std_msgs::msg::String>(
            "/arm2_path/status", 10, [&outcome](const std_msgs::msg::String& message) {
                if (message.data.find("|failed|") != std::string::npos ||
                    message.data.find("|completed|") != std::string::npos) outcome = message.data;
            });
        const auto wait_for = [&node](const auto& predicate) {
            const auto deadline = std::chrono::steady_clock::now() + 2s;
            while (!predicate() && std::chrono::steady_clock::now() < deadline) {
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(10ms);
            }
            check(predicate());
        };
        wait_for([&] { return scan->get_subscription_count() == 1 &&
                              status->get_publisher_count() == 1; });
        arm_manual_interfaces::msg::CheckedPath route;
        route.trajectory.header.frame_id = "arm2_cartesionbase_link";
        route.trajectory.poses.resize(2);
        for (auto& pose : route.trajectory.poses) pose.orientation.w = 1.0;
        const auto send_scan = [&](bool fresh_stamp) {
            if (fresh_stamp) route.trajectory.header.stamp = node->now();
            outcome.clear();
            scan->publish(route);
            wait_for([&] { return !outcome.empty(); });
        };
        auto stop=node->create_client<std_srvs::srv::Trigger>("/arm2_manual/stop");
        auto request=std::make_shared<arm_manual_interfaces::srv::JogJoint::Request>();
        request->joint_index=2; request->delta_radians=0.01; request->speed_scale=0.05;
        check(!call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        auto setting=std::make_shared<std_srvs::srv::SetBool::Request>(); setting->data=true;
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success);
        auto accepted=call<arm_manual_interfaces::srv::JogJoint>(node,jog,request);
        check(accepted->success && accepted->target_positions[2]==0.01 && fake->moves==1);
        check(!call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        check(call<std_srvs::srv::Trigger>(node,stop,std::make_shared<std_srvs::srv::Trigger::Request>())->success);
        check(fake->stops==1);
        request->delta_radians=0.3;
        check(!call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        request->delta_radians=0.01;
        check(call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        std::this_thread::sleep_for(1500ms);
        check(fake->stops>=2 && !agv_hardware::HardwareTestAccess::manual(hardware));
        check(!call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        auto cart_req=std::make_shared<arm_manual_interfaces::srv::JogCartesian::Request>();
        cart_req->axis=0; cart_req->frame=0; cart_req->delta=0.001;
        cart_req->linear_speed_m_s=0.001; cart_req->angular_speed_rad_s=0.01;
        check(!call<arm_manual_interfaces::srv::JogCartesian>(node,cart,cart_req)->success);
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success);
        cart_req->frame=2;
        check(!call<arm_manual_interfaces::srv::JogCartesian>(node,cart,cart_req)->success);
        cart_req->frame=0;
        auto cart_result=call<arm_manual_interfaces::srv::JogCartesian>(node,cart,cart_req);
        check(cart_result->success && std::abs(cart_result->target_pose[0]-0.001)<1e-10);
        check(!call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        check(!call<arm_manual_interfaces::srv::JogCartesian>(node,cart,cart_req)->success);
        setting->data=false;
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success);
        check(!fake->moving && !agv_hardware::HardwareTestAccess::manual(hardware));
        auto target = std::make_shared<arm_manual_interfaces::srv::MoveTarget::Request>();
        target->target = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
        target->speed_scale = 0.05;
        check(!call<arm_manual_interfaces::srv::MoveTarget>(node, move, target)->success);
        setting->data = true;
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success);
        auto move_result = call<arm_manual_interfaces::srv::MoveTarget>(node, move, target);
        check(move_result->success && move_result->target == target->target);
        check(!call<arm_manual_interfaces::srv::MoveTarget>(node, move, target)->success);
        route.start_joints_rad = target->target;
        send_scan(true);
        check(outcome.find("|failed|") != std::string::npos && fake->scan_points == 0);
        setting->data = false;
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success && !fake->moving);
        route.start_joints_rad[0] += 0.1;
        send_scan(true);
        check(outcome.find("|failed|") != std::string::npos && fake->scan_points == 0);
        route.start_joints_rad = target->target;
        send_scan(true);
        check(outcome.find("|completed|2|") != std::string::npos && fake->scan_points == 2);
        check(fake->scan_speed == 20.0);
        send_scan(false);
        check(outcome.find("|failed|") != std::string::npos && fake->scan_points == 2);
        setting->data = true;
        check(call<std_srvs::srv::SetBool>(node,enable,setting)->success);
        check(call<arm_manual_interfaces::srv::JogJoint>(node,jog,request)->success);
        check(hardware.on_deactivate(state)==Return::SUCCESS);
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; result=1; }
    rclcpp::shutdown(); return result;
}
