#include "dual_arm_controller/fr3_controller.hpp"

using namespace std::placeholders;
using namespace std::chrono_literals;

FR3Controller::FR3Controller(std::shared_ptr<rclcpp::Node> node)
{
    node_ = node;

    // Reentrant group so the controller switch can run while other callbacks are busy
    switch_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    switch_client_ = node_->create_client<SwitchController>(
        "controller_manager/switch_controller",
        rclcpp::ServicesQoS(),
        switch_cb_group_);

    visual_servoing_server_ = node_->create_service<SetBool>(
        "set_visual_servoing",
        std::bind(&FR3Controller::visual_servoing_callback, this, _1, _2),
        rclcpp::ServicesQoS(),
        switch_cb_group_);

    reset_server_ = node_->create_service<Trigger>(
        "reset",
        std::bind(&FR3Controller::reset_callback, this, _1, _2),
        rclcpp::ServicesQoS(),
        switch_cb_group_);

    visual_servoing_pub_ = node_->create_publisher<std_msgs::msg::Bool>("visual_servoing", 10);

}

// Set up MoveIt for the arm, kept out of the constructor because it needs a fully spun node
void FR3Controller::init()
{
    const std::string mg_ns = node_->get_namespace();
    MoveGroupInterface::Options arm_opts("fr3_arm", "robot_description", mg_ns);

    arm_ = std::make_shared<MoveGroupInterface>(node_, arm_opts);

    arm_->setMaxVelocityScalingFactor(kVelocityScaling);
    arm_->setMaxAccelerationScalingFactor(kAccelerationScaling);

    RCLCPP_INFO(node_->get_logger(), "FR3 controller ready in pose mode");
}

void FR3Controller::visual_servoing_callback(const std::shared_ptr<SetBool::Request> request, std::shared_ptr<SetBool::Response> response)
{
    const bool want_visual_servoing = request->data;

    // Nothing to do if we are already in the requested mode
    if (want_visual_servoing == visual_servoing_.load())
    {
        response->success = true;
        response->message = want_visual_servoing ? "Already in visual servoing mode" : "Already in pose mode";
        return;
    }

    if (want_visual_servoing)
    {
        // Move to a known pose first so servoing starts from a safe configuration
        if (!getReady())
        {
            response->success = false;
            response->message = "Failed to reach ready pose; staying in pose mode";
            RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
            return;
        }

        // Hand the arm to the velocity controller for differential IK streaming.
        if (!switchControllers(kVelocityController, kTrajectoryController))
        {
            response->success = false;
            response->message = "Failed to switch to velocity controller; staying in pose mode";
            RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
            return;
        }
    }
    else
    {
        // Hand the arm back to the trajectory controller for pose-mode planning.
        if (!switchControllers(kTrajectoryController, kVelocityController))
        {
            response->success = false;
            response->message = "Failed to switch to trajectory controller";
            RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
            return;
        }
    }

    visual_servoing_.store(want_visual_servoing);

    // Let the servoing node know whether it should start or stop streaming
    std_msgs::msg::Bool msg;
    msg.data = want_visual_servoing;
    visual_servoing_pub_->publish(msg);

    response->success = true;
    response->message = want_visual_servoing ? "Switched to visual servoing mode" : "Switched to pose mode";
    RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
}

void FR3Controller::reset_callback(const std::shared_ptr<Trigger::Request> request,
                                   std::shared_ptr<Trigger::Response> response)
{
    (void)request;
    RCLCPP_INFO(node_->get_logger(), "Received reset request");

    if (visual_servoing_.load())
    {
        // Tell the servoing node to stop streaming (it publishes zero velocity),
        // then wait for the trajectory controller to take over before planning.
        std_msgs::msg::Bool msg;
        msg.data = false;
        visual_servoing_pub_->publish(msg);

        if (!switchControllers(kTrajectoryController, kVelocityController))
        {
            response->success = false;
            response->message = "Reset failed: could not switch to trajectory controller";
            RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
            return;
        }

        visual_servoing_.store(false);
    }

    const bool success = getReady();

    response->success = success;
    response->message = success ? "FR3 reset to ready pose" : "FR3 reset failed to reach ready pose";

    if (!success)
        RCLCPP_ERROR(node_->get_logger(), "%s", response->message.c_str());
    else
        RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
}

// Ask controller_manager to swap the active arm controller
bool FR3Controller::switchControllers(const std::string &activate, const std::string &deactivate)
{
    if (!switch_client_->wait_for_service(2s))
    {
        RCLCPP_ERROR(node_->get_logger(), "switch_controller service unavailable");
        return false;
    }

    auto request = std::make_shared<SwitchController::Request>();
    request->activate_controllers = {activate};
    request->deactivate_controllers = {deactivate};
    request->strictness = SwitchController::Request::BEST_EFFORT;
    request->activate_asap = true;

    auto future = switch_client_->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready)
    {
        RCLCPP_ERROR(node_->get_logger(), "Controller switch timed out");
        return false;
    }

    if (!future.get()->ok)
    {
        RCLCPP_ERROR(node_->get_logger(), "Controller switch rejected");
        return false;
    }

    return true;
}

// Plan and move the arm to the named ready pose from the SRDF
bool FR3Controller::getReady()
{
    arm_->setStartStateToCurrentState();
    arm_->setNamedTarget("ready");
    return planAndExecute(arm_);
}

bool FR3Controller::planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface)
{
    MoveGroupInterface::Plan plan;

    if(interface->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node_->get_logger(), "Planning failed!");
        return false;
    }

    if(interface->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(node_->get_logger(), "Execution failed!");
        return false;
    }

    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("controller");
    auto controller = std::make_shared<FR3Controller>(node);

    // Spin in a separate thread so init can use MoveIt which needs a live node
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    std::thread spin_thread([&executor]() { executor.spin(); });

    controller->init();

    spin_thread.join();
    rclcpp::shutdown();
    return 0;
}
