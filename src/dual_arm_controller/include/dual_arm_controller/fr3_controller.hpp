#ifndef FR3_CONTROLLER_HPP
#define FR3_CONTROLLER_HPP

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/bool.hpp>

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using SwitchController = controller_manager_msgs::srv::SwitchController;
using SetBool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;

// Drives the FR3 arm and switches it between pose mode and visual servoing.
class FR3Controller
{
public:
    // Create the servers, publisher and controller switch client.
    FR3Controller(std::shared_ptr<rclcpp::Node> node);

    // Set up MoveIt and move the arm to its ready pose.
    void init();

private:

    // Handle a request to enter or leave visual servoing mode.
    void visual_servoing_callback(const std::shared_ptr<SetBool::Request> request,
                                  std::shared_ptr<SetBool::Response> response);
    // Ask controller_manager to swap the active arm controller.
    bool switchControllers(const std::string &activate, const std::string &deactivate);

    // Stop servoing if needed and return the arm to its ready pose.
    void reset_callback(const std::shared_ptr<Trigger::Request> request,
                        std::shared_ptr<Trigger::Response> response);

    // Plan and move the arm to the named ready pose.
    bool getReady();
    // Plan then execute a motion on the given move group.
    bool planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface);

    // Controllers swapped between pose mode and servoing
    static constexpr const char *kTrajectoryController = "fr3_arm_controller";
    static constexpr const char *kVelocityController = "fr3_arm_velocity_controller";

    static constexpr double kVelocityScaling = 0.39;
    static constexpr double kAccelerationScaling = 0.5;

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<MoveGroupInterface> arm_;

    rclcpp::Service<SetBool>::SharedPtr visual_servoing_server_;
    rclcpp::Service<Trigger>::SharedPtr reset_server_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr visual_servoing_pub_;
    rclcpp::Client<SwitchController>::SharedPtr switch_client_;
    rclcpp::CallbackGroup::SharedPtr switch_cb_group_;

    std::atomic<bool> visual_servoing_{false};  // true while in servoing mode
};

#endif  // FR3_CONTROLLER_HPP
