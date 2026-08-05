#include "dual_arm_controller/ur5_controller.hpp"

using namespace std::placeholders;

UR5Controller::UR5Controller(std::shared_ptr<rclcpp::Node> node)
{
    node_ = node;

    // Separate callback groups so pose, trajectory and reset can run without blocking each other
    pose_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    trajectory_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    reset_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    const std::string mg_ns = node_->get_namespace();
    MoveGroupInterface::Options arm_opts("ur5_arm", "robot_description", mg_ns);
    MoveGroupInterface::Options gripper_opts("ur5_gripper", "robot_description", mg_ns);
    
    arm_ = std::make_shared<MoveGroupInterface>(node_, arm_opts);
    gripper_ = std::make_shared<MoveGroupInterface>(node_, gripper_opts);

    arm_->setMaxVelocityScalingFactor(kVelocityScaling);
    arm_->setMaxAccelerationScalingFactor(kAccelerationScaling);

    gripper_->setMaxVelocityScalingFactor(0.6);
    gripper_->setMaxAccelerationScalingFactor(0.4);

    gripper_client_ = rclcpp_action::create_client<GripperCommand>(
        node_, "gripper_controller/gripper_cmd", pose_cb_group_);

    ur5_pose_server_ = rclcpp_action::create_server<Motion>(
        node_,
        "pose_server",
        std::bind(&UR5Controller::pose_goal_callback, this, _1, _2),
        std::bind(&UR5Controller::pose_cancel_callback, this, _1),
        std::bind(&UR5Controller::pose_handle_accepted_callback, this, _1),
        rcl_action_server_get_default_options(),
        pose_cb_group_
    );

    ur5_trajectory_server_ = rclcpp_action::create_server<Trajectory>(
        node_,
        "trajectory_server",
        std::bind(&UR5Controller::trajectory_goal_callback, this, _1, _2),
        std::bind(&UR5Controller::trajectory_cancel_callback, this, _1),
        std::bind(&UR5Controller::trajectory_handle_accepted_callback, this, _1),
        rcl_action_server_get_default_options(),
        trajectory_cb_group_
    );

    ur5_reset_server_ = node_->create_service<Trigger>(
        "reset",
        std::bind(&UR5Controller::reset_callback, this, _1, _2),
        rclcpp::ServicesQoS(),
        reset_cb_group_
    );

    // On launch the cube may still be welded from a previous run so drop it once things are up
    startup_detach_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(kStartupDetachPeriodMs),
        std::bind(&UR5Controller::releaseObjectOnStartup, this));
}

// Timer that keeps retrying until the detach subscriber shows up then fires once
void UR5Controller::releaseObjectOnStartup()
{
    if(!detach_pub_.Valid())
    {
        detach_pub_ = gz_node_.Advertise<gz::msgs::Empty>(kDetachTopic);
    }

    // Wait for the plugin to connect but give up after a while so we do not retry forever
    if(!detach_pub_.HasConnections())
    {
        if(++startup_detach_ticks_ >= kStartupDetachMaxTicks)
        {
            startup_detach_timer_->cancel();
            RCLCPP_WARN(node_->get_logger(), "No subscriber on %s at startup", kDetachTopic);
        }

        return;
    }

    startup_detach_timer_->cancel();

    if(!detach_pub_.Publish(gz::msgs::Empty()))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to publish startup detach on %s", kDetachTopic);
        return;
    }

    RCLCPP_INFO(node_->get_logger(), "Released cube at startup via %s", kDetachTopic);
}

rclcpp_action::GoalResponse UR5Controller::pose_goal_callback(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Motion::Goal> goal)
{
    (void)uuid;
    RCLCPP_INFO(node_->get_logger(), "Received a goal");

    // Policy: Refuse new goals if there is an active goal
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);

        if(pose_goal_handle_ && pose_goal_handle_->is_active())
        {
            RCLCPP_INFO(node_->get_logger(), "Rejected goal because another goal is currently active");
            return rclcpp_action::GoalResponse::REJECT;
        }
    }

    if(robot_busy_)
    {
        RCLCPP_INFO(node_->get_logger(), "Rejected goal because another goal is currently active");
        return rclcpp_action::GoalResponse::REJECT;
    }

    if (!validateMotionGoal(*goal))
    {
        RCLCPP_WARN(node_->get_logger(), "Rejected invalid motion goal");
        return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_->get_logger(), "Accepted goal");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse UR5Controller::pose_cancel_callback(const std::shared_ptr<MotionGoalHandle> goal_handle)
{
    RCLCPP_INFO(node_->get_logger(), "Received request to cancel goal");
    (void)goal_handle;
    arm_->stop();
    gripper_->stop();
    return rclcpp_action::CancelResponse::ACCEPT;
}

void UR5Controller::pose_handle_accepted_callback(const std::shared_ptr<MotionGoalHandle> goal_handle)
{
    (void)goal_handle;
    RCLCPP_INFO(node_->get_logger(), "Executing the goal...");
    execute_pose_goal(goal_handle);
}

// Runs a pick, drop or home command and reports the result back to the client
void UR5Controller::execute_pose_goal(const std::shared_ptr<MotionGoalHandle> goal_handle)
{
    robot_busy_.store(true, std::memory_order_release);
    
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        pose_goal_handle_ = goal_handle;
    }
    
    const auto goal = goal_handle->get_goal();

    bool success = false;

    switch (goal->command)
    {
        case Motion::Goal::PICK:
        {
            success = pick(goal_handle);
            break;
        }

        case Motion::Goal::DROP:
        {
            success = drop(goal_handle);
            break;
        }
        case Motion::Goal::HOME:
        {
            success = goHome();
            break;
        }

        default:
        {
            auto result = std::make_shared<Motion::Result>();
            result->success = false;
            result->message = "Unknown command";
            goal_handle->abort(result);
            robot_busy_.store(false, std::memory_order_release);
            return;
        }
    }

    robot_busy_.store(false, std::memory_order_release);

    auto result = std::make_shared<Motion::Result>();
    result->success = success;

    if(goal_handle->is_canceling())
    {
        result->message = "Motion cancelled";
        goal_handle->canceled(result);
    }
    else if(success)
    {
        result->message = "Motion completed successfully";
        goal_handle->succeed(result);
    }
    else
    {
        result->message = "Motion failed";
        goal_handle->abort(result);
    }
}

// Checked between steps so a cancel request sends the arm home instead of continuing
bool UR5Controller::motionCancelled(const std::shared_ptr<MotionGoalHandle> &goal_handle)
{
    if(!goal_handle->is_canceling())
    {
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Motion cancelled, returning home");
    goHome();
    return true;
}

// Full pick sequence, open, approach from above, descend, grasp, attach and retreat
bool UR5Controller::pick(const std::shared_ptr<MotionGoalHandle> &goal_handle)
{
    if(!openGripper())
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: openGripper failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!moveToPose(kObjectX, kObjectY, kApproachZ, kGraspRoll, kGraspPitch, kGraspYaw, false))
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: move to approach pose failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!moveToPose(kObjectX, kObjectY, kPickZ, kGraspRoll, kGraspPitch, kGraspYaw, true))
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: move to grasp pose failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!closeGripper())
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: closeGripper failed");
        return false;
    }

    // Let the fingers settle on the cube before we weld it on
    std::this_thread::sleep_for(std::chrono::milliseconds(kGraspSettleMs));

    // Weld the cube to the gripper so it moves with the arm
    if(!attachObject())
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: attachObject failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!moveToPose(kObjectX, kObjectY, kApproachZ, kGraspRoll, kGraspPitch, kGraspYaw, true))
    {
        RCLCPP_ERROR(node_->get_logger(), "Pick aborted: retreat failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    return goHome();
}

// Full drop sequence, approach, lower, release the weld, open and retreat
bool UR5Controller::drop(const std::shared_ptr<MotionGoalHandle> &goal_handle)
{
    if(!moveToPose(kObjectX, kObjectY, kApproachZ, kGraspRoll, kGraspPitch, kGraspYaw, false))
    {
        RCLCPP_ERROR(node_->get_logger(), "Drop aborted: move to approach pose failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!moveToPose(kObjectX, kObjectY, kDropZ, kGraspRoll, kGraspPitch, kGraspYaw, true))
    {
        RCLCPP_ERROR(node_->get_logger(), "Drop aborted: move to drop pose failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!detachObject())
    {
        RCLCPP_ERROR(node_->get_logger(), "Drop aborted: detachObject failed");
        return false;
    }

    if(!openGripper())
    {
        RCLCPP_ERROR(node_->get_logger(), "Drop aborted: openGripper failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    if(!moveToPose(kObjectX, kObjectY, kApproachZ, kGraspRoll, kGraspPitch, kGraspYaw, true))
    {
        RCLCPP_ERROR(node_->get_logger(), "Drop aborted: retreat failed");
        return false;
    }

    if(motionCancelled(goal_handle))
    {
        return false;
    }

    return goHome();
}

// Move the arm to a world pose, either free joint planning or a straight cartesian line
bool UR5Controller::moveToPose(double x, double y, double z, double roll, double pitch, double yaw, bool cartesian)
{
    // Convert the roll pitch yaw target into a quaternion for MoveIt
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    q = q.normalize();

    geometry_msgs::msg::PoseStamped target_pose;
    target_pose.header.frame_id = "world";
    target_pose.pose.position.x = x;
    target_pose.pose.position.y = y;
    target_pose.pose.position.z = z;
    target_pose.pose.orientation.w = q.getW();
    target_pose.pose.orientation.x = q.getX();
    target_pose.pose.orientation.y = q.getY();
    target_pose.pose.orientation.z = q.getZ();

    arm_->setStartStateToCurrentState();

    // Normal case, let the planner find any path to the target
    if(!cartesian)
    {
        arm_->setPoseTarget(target_pose);
        return planAndExecute(arm_);
    }

    // Cartesian case, keep the tool on a straight line, used near the object
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target_pose.pose);

    moveit_msgs::msg::RobotTrajectory trajectory;

    double fraction = arm_->computeCartesianPath(waypoints, 0.01, trajectory);

    // Anything short of the full path means it could not stay on the line so treat it as a failure
    if(fraction < 1.0)
    {
        RCLCPP_ERROR(node_->get_logger(), "Cartesian path planning failed! Achieved fraction: %f", fraction);
        return false;
    }

    return arm_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
}

rclcpp_action::GoalResponse UR5Controller::trajectory_goal_callback(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Trajectory::Goal> goal)
{
    (void)uuid;
    (void)goal;
    RCLCPP_INFO(node_->get_logger(), "Received a trajectory goal");

    // Policy: Refuse new goals if there is an active goal
    {
        std::lock_guard<std::mutex> lock(trajectory_mutex_);

        if(trajectory_goal_handle_ && trajectory_goal_handle_->is_active())
        {
            RCLCPP_INFO(node_->get_logger(), "Rejected goal because another goal is currently active");
            return rclcpp_action::GoalResponse::REJECT;
        }
    }

    if(robot_busy_)
    {
        RCLCPP_INFO(node_->get_logger(), "Rejected goal because another goal is currently active");
        return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_->get_logger(), "Accepted trajectory goal");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse UR5Controller::trajectory_cancel_callback(const std::shared_ptr<TrajectoryGoalHandle> goal_handle)
{
    RCLCPP_INFO(node_->get_logger(), "Received request to cancel goal");
    (void)goal_handle;
    arm_->stop();
    gripper_->stop();
    return rclcpp_action::CancelResponse::ACCEPT;
}

void UR5Controller::reset_callback(const std::shared_ptr<Trigger::Request> request,
                                   std::shared_ptr<Trigger::Response> response)
{
    (void)request;
    RCLCPP_INFO(node_->get_logger(), "Received reset request");

    arm_->stop();
    gripper_->stop();

    // Wait for any running goal to actually finish before we take over and go home
    for (int i = 0; robot_busy_.load(std::memory_order_acquire) && i < kResetWaitTicks; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(kResetWaitMs));

    if (robot_busy_.load(std::memory_order_acquire))
    {
        RCLCPP_ERROR(node_->get_logger(), "Reset timed out waiting for the active goal to stop");
        response->success = false;
        response->message = "Timed out waiting for the active goal to stop";
        return;
    }

    const bool success = goHome();

    response->success = success;
    response->message = success ? "UR5 reset to home" : "UR5 reset failed to reach home";

    if (!success)
        RCLCPP_ERROR(node_->get_logger(), "Reset failed to reach home");
}

void UR5Controller::trajectory_handle_accepted_callback(const std::shared_ptr<TrajectoryGoalHandle> goal_handle)
{
    (void)goal_handle;
    RCLCPP_INFO(node_->get_logger(), "Executing the goal...");
    execute_trajectory_goal(goal_handle);
}

void UR5Controller::execute_trajectory_goal(const std::shared_ptr<TrajectoryGoalHandle> goal_handle)
{
    robot_busy_.store(true, std::memory_order_release);
    
    {
        std::lock_guard<std::mutex> lock(trajectory_mutex_);
        trajectory_goal_handle_ = goal_handle;
    }
    
    const auto goal = goal_handle->get_goal();

    if (goal->iterations == 0)
    {
        auto result = std::make_shared<Trajectory::Result>();
        result->success = false;
        result->message = "iterations must be at least 1";
        goal_handle->abort(result);
        robot_busy_.store(false, std::memory_order_release);
        return;
    }

    bool success = startTrajectory(goal->iterations);

    robot_busy_.store(false, std::memory_order_release);

    auto result = std::make_shared<Trajectory::Result>();
    result->success = success;

    if(success)
    {
        result->message = "Trajectory completed successfully";
        goal_handle->succeed(result);
    }
    else
    {
        result->message = "Trajectory failed";
        goal_handle->abort(result);
    }
}

bool UR5Controller::goHome()
{
    arm_->setStartStateToCurrentState();
    arm_->setNamedTarget("home");
    return planAndExecute(arm_);
}

bool UR5Controller::waitForSubscriber(gz::transport::Node::Publisher &pub, const char *topic)
{
    for(int i = 0; i < kSubscriberWaitTicks; ++i)
    {
        if(pub.HasConnections())
        {
            return true;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(kSubscriberWaitMs));
    }

    RCLCPP_ERROR(node_->get_logger(), "No subscriber on %s", topic);
    return false;
}

// Tell the gazebo plugin to weld the cube to the gripper
bool UR5Controller::attachObject()
{
    if(!attach_pub_.Valid())
    {
        attach_pub_ = gz_node_.Advertise<gz::msgs::Empty>(kAttachTopic);
    }

    if(!waitForSubscriber(attach_pub_, kAttachTopic))
    {
        return false;
    }

    if(!attach_pub_.Publish(gz::msgs::Empty()))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to publish attach on %s", kAttachTopic);
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Attach requested on %s", kAttachTopic);
    return true;
}

// Tell the gazebo plugin to release the welded cube
bool UR5Controller::detachObject()
{
    if(!detach_pub_.Valid())
    {
        detach_pub_ = gz_node_.Advertise<gz::msgs::Empty>(kDetachTopic);
    }

    if(!waitForSubscriber(detach_pub_, kDetachTopic))
    {
        return false;
    }

    if(!detach_pub_.Publish(gz::msgs::Empty()))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to publish detach on %s", kDetachTopic);
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "Detach requested on %s", kDetachTopic);
    return true;
}

bool UR5Controller::openGripper()
{
    return commandGripper(kGripperOpen);
}

bool UR5Controller::closeGripper()
{
    double stalled_position = 0.0;

    if(!commandGripper(kGripperClosed, &stalled_position))
    {
        return false;
    }

    // If it reached the fully closed target there was nothing to grab so we are done
    if(stalled_position >= kGripperClosed - kGripperHoldEpsilon)
    {
        return true;
    }

    // It stalled on the cube so re command that position, otherwise the fingers keep driving in
    RCLCPP_INFO(node_->get_logger(), "Holding gripper at %.4f", stalled_position);
    return commandGripper(stalled_position);
}

// Send one gripper position goal and wait for it to finish, optionally reporting where it ended up
bool UR5Controller::commandGripper(double position, double *final_position)
{
    if(!gripper_client_->wait_for_action_server(std::chrono::seconds(5)))
    {
        RCLCPP_ERROR(node_->get_logger(), "Gripper action server unavailable");
        return false;
    }

    GripperCommand::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = 0.0;  // 0 => use controller's configured max_effort (controllers.yaml)

    auto goal_future = gripper_client_->async_send_goal(goal);
    
    if(goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
        RCLCPP_ERROR(node_->get_logger(), "Gripper goal was not accepted in time");
        return false;
    }

    auto goal_handle = goal_future.get();

    if(!goal_handle)
    {
        RCLCPP_ERROR(node_->get_logger(), "Gripper goal was rejected");
        return false;
    }

    auto result_future = gripper_client_->async_get_result(goal_handle);

    if(result_future.wait_for(std::chrono::seconds(15)) != std::future_status::ready)
    {
        RCLCPP_ERROR(node_->get_logger(), "Gripper result timed out");
        return false;
    }

    const auto wrapped_result = result_future.get();
    const auto &r = wrapped_result.result;

    RCLCPP_INFO(node_->get_logger(),
                "Gripper done: position=%.4f effort=%.3f stalled=%s reached_goal=%s",
                r->position, r->effort,
                r->stalled ? "true" : "false",
                r->reached_goal ? "true" : "false");

    if(final_position != nullptr)
    {
        *final_position = r->position;
    }

    // A grasp that stalls against the object is a success, not a failure.
    if(wrapped_result.code != rclcpp_action::ResultCode::SUCCEEDED)
    {
        RCLCPP_ERROR(node_->get_logger(), "Gripper action did not succeed");
        return false;
    }

    return r->reached_goal || r->stalled;
}

bool UR5Controller::planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface)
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

bool UR5Controller::validateMotionGoal(const Motion::Goal & goal)
{
    switch (goal.command)
    {
    case Motion::Goal::PICK:
    case Motion::Goal::DROP:
        return true;

    default:
        return false;
    }
}

// Add a circle of waypoints around the base pose in the y z plane
void UR5Controller::appendCircle(const geometry_msgs::msg::Pose &base, std::vector<geometry_msgs::msg::Pose> &waypoints)
{
    for (int i = 1; i <= kPointsPerShape; ++i)
    {
        const double t = static_cast<double>(i) / kPointsPerShape;
        const double theta = 2.0 * M_PI * t;

        geometry_msgs::msg::Pose pose = base;
        pose.position.y += kRadius * std::cos(theta);
        pose.position.z += kRadius * std::sin(theta);
        pose.position.x += kXAmplitude * std::sin(theta);

        waypoints.push_back(pose);
    }
}

// Add a figure eight style lissajous curve of waypoints around the base pose
void UR5Controller::appendLissajous(const geometry_msgs::msg::Pose &base, std::vector<geometry_msgs::msg::Pose> &waypoints)
{
    for (int i = 1; i <= kPointsPerShape; ++i)
    {
        const double t = static_cast<double>(i) / kPointsPerShape;
        const double theta = 2.0 * M_PI * t;
            
        geometry_msgs::msg::Pose pose = base;
        pose.position.y += kRadius + kRadius * std::sin(theta);
        pose.position.z += kRadius * std::sin(2.0 * theta) / 2.0;
        pose.position.x += kXAmplitude * std::sin(theta);

        waypoints.push_back(pose);
    }
}

// Trace the circle and lissajous shapes a number of times, used to demo cartesian motion
bool UR5Controller::startTrajectory(uint32_t iterations)
{
    // Start from home so every run traces the shapes from the same place
    if (!goHome())
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to reach home before trajectory");
        return false;
    }

    const auto base_pose = arm_->getCurrentPose().pose;

    for (uint32_t i = 0; i < iterations; ++i)
    {
        // Stop cleanly between shapes if the user cancelled
        {
            std::lock_guard<std::mutex> lock(trajectory_mutex_);

            if (trajectory_goal_handle_ && trajectory_goal_handle_->is_canceling())
            {
                RCLCPP_INFO(node_->get_logger(), "Trajectory cancelled after %u iteration(s)", i);
                return false;
            }
        }

        std::vector<geometry_msgs::msg::Pose> raw_waypoints;

        appendCircle(base_pose, raw_waypoints);
        appendLissajous(base_pose, raw_waypoints);

        // Drop points that are too close together, TOTG rejects near duplicate waypoints
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.reserve(raw_waypoints.size());

        for (const auto &p : raw_waypoints)
        {
            if (waypoints.empty())
            {
                waypoints.push_back(p);
                continue;
            }
            const auto &prev = waypoints.back().position;
            const double dx = p.position.x - prev.x;
            const double dy = p.position.y - prev.y;
            const double dz = p.position.z - prev.z;
            if (std::sqrt(dx * dx + dy * dy + dz * dz) >= kWaypointDedupeDist)
                waypoints.push_back(p);
        }

        arm_->setStartStateToCurrentState();

        moveit_msgs::msg::RobotTrajectory trajectory;
        const double fraction = arm_->computeCartesianPath(waypoints, 0.01, trajectory);

        if (fraction < 1.0)
        {
            RCLCPP_ERROR(node_->get_logger(), "Cartesian path failed on iteration %u. Fraction = %.2f", i + 1, fraction);
            return false;
        }

        // Cartesian paths come out untimed so add velocity and acceleration limits before running
        robot_trajectory::RobotTrajectory rt(arm_->getRobotModel(), "ur5_arm");
        rt.setRobotTrajectoryMsg(*arm_->getCurrentState(), trajectory);

        trajectory_processing::TimeOptimalTrajectoryGeneration totg;

        if (!totg.computeTimeStamps(rt, kVelocityScaling, kAccelerationScaling))
        {
            RCLCPP_ERROR(node_->get_logger(), "Time parameterization failed on iteration %u", i + 1);
            return false;
        }

        rt.getRobotTrajectoryMsg(trajectory);

        const auto exec_code = arm_->execute(trajectory);

        if (exec_code != moveit::core::MoveItErrorCode::SUCCESS)
        {
            RCLCPP_ERROR(node_->get_logger(), "Execution failed on iteration %u (code %d)", i + 1, exec_code.val);
            return false;
        }

        RCLCPP_INFO(node_->get_logger(), "Completed iteration %u/%u", i + 1, iterations);
    }

    goHome();

    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("controller");
    auto controller = UR5Controller(node);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}