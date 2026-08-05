#ifndef UR5_CONTROLLER_HPP
#define UR5_CONTROLLER_HPP

#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include "rclcpp_action/rclcpp_action.hpp"
#include "dual_arm_interfaces/action/motion.hpp"
#include "dual_arm_interfaces/action/trajectory.hpp"
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/empty.pb.h>
#include <thread>
#include <chrono>

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using GripperCommand = control_msgs::action::GripperCommand;
using Motion = dual_arm_interfaces::action::Motion;
using MotionGoalHandle = rclcpp_action::ServerGoalHandle<Motion>;
using Trajectory = dual_arm_interfaces::action::Trajectory;
using TrajectoryGoalHandle = rclcpp_action::ServerGoalHandle<Trajectory>;
using Trigger = std_srvs::srv::Trigger;

// Drives the UR5 arm and gripper for pick, drop and trajectory demos.
class UR5Controller
{
public:
    // Create the action servers, gripper client and reset service.
    UR5Controller(std::shared_ptr<rclcpp::Node> node);

private:

    // Accept or reject an incoming pick, drop or home goal.
    rclcpp_action::GoalResponse pose_goal_callback(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Motion::Goal> goal);
    // Stop the arm and gripper when a pose goal is cancelled.
    rclcpp_action::CancelResponse pose_cancel_callback(const std::shared_ptr<MotionGoalHandle> goal_handle);
    // Kick off execution of an accepted pose goal.
    void pose_handle_accepted_callback(const std::shared_ptr<MotionGoalHandle> goal_handle);
    // Run the requested pick, drop or home command and report the result.
    void execute_pose_goal(const std::shared_ptr<MotionGoalHandle> goal_handle);
    // Check that the goal command is one we support.
    bool validateMotionGoal(const Motion::Goal & goal);

    // Accept or reject an incoming trajectory goal.
    rclcpp_action::GoalResponse trajectory_goal_callback(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Trajectory::Goal> goal);
    // Stop the arm and gripper when a trajectory goal is cancelled.
    rclcpp_action::CancelResponse trajectory_cancel_callback(const std::shared_ptr<TrajectoryGoalHandle> goal_handle);
    // Kick off execution of an accepted trajectory goal.
    void trajectory_handle_accepted_callback(const std::shared_ptr<TrajectoryGoalHandle> goal_handle);
    // Run the trajectory goal and report the result.
    void execute_trajectory_goal(const std::shared_ptr<TrajectoryGoalHandle> goal_handle);

    // Move the arm to a world pose, either free planning or a straight cartesian line.
    bool moveToPose(double x, double y, double z, double roll, double pitch, double yaw, bool cartesian = false);
    // Move the arm to its named home pose.
    bool goHome();
    // Open the gripper fully.
    bool openGripper();
    // Close the gripper and hold it wherever it stalls on the object.
    bool closeGripper();
    // Send one gripper position goal and wait for it to finish.
    bool commandGripper(double position, double *final_position = nullptr);
    // Plan then execute a motion on the given move group.
    bool planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface);

    // Timer callback that drops any leftover welded cube at startup.
    void releaseObjectOnStartup();
    // Wait for the gazebo plugin to subscribe before publishing.
    bool waitForSubscriber(gz::transport::Node::Publisher &pub, const char *topic);
    // Ask the gazebo plugin to weld the cube to the gripper.
    bool attachObject();
    // Ask the gazebo plugin to release the welded cube.
    bool detachObject();


    // Full pick sequence, approach, grasp, attach and retreat.
    bool pick(const std::shared_ptr<MotionGoalHandle> &goal_handle);
    // Full drop sequence, approach, release, open and retreat.
    bool drop(const std::shared_ptr<MotionGoalHandle> &goal_handle);
    // Return true and send the arm home if the goal was cancelled.
    bool motionCancelled(const std::shared_ptr<MotionGoalHandle> &goal_handle);

    // Stop any active goal and return the arm to home.
    void reset_callback(const std::shared_ptr<Trigger::Request> request,
                        std::shared_ptr<Trigger::Response> response);

    // Trace the demo shapes the given number of times.
    bool startTrajectory(uint32_t iterations);
    // Append a circle of waypoints around the base pose.
    void appendCircle(const geometry_msgs::msg::Pose &base, std::vector<geometry_msgs::msg::Pose> &waypoints);
    // Append a lissajous curve of waypoints around the base pose.
    void appendLissajous(const geometry_msgs::msg::Pose &base, std::vector<geometry_msgs::msg::Pose> &waypoints);

    // Demo shape size and resolution
    static constexpr double kRadius = 0.2;
    static constexpr int kPointsPerShape = 100;

    static constexpr double kXAmplitude = 0.25;

    static constexpr double kWaypointDedupeDist = 0.001;  // TOTG guard, drop points under 1mm apart
    static constexpr double kVelocityScaling = 0.30;
    static constexpr double kAccelerationScaling = 0.5;

    // Cube position and pick/drop heights
    static constexpr double kObjectX = -0.83;
    static constexpr double kObjectY = -0.13;
    static constexpr double kApproachZ = 1.05;
    static constexpr double kPickZ = 0.97;
    static constexpr double kDropZ = 0.977;

    // Top down grasp orientation
    static constexpr double kGraspRoll = 3.14159;
    static constexpr double kGraspPitch = 0.0;
    static constexpr double kGraspYaw = 1.57;

    // Gripper open and closed targets
    static constexpr double kGripperOpen = 0.0;
    static constexpr double kGripperClosed = 0.8;

    static constexpr double kGripperHoldEpsilon = 0.01;  // near enough to count as fully closed
    static constexpr int kGraspSettleMs = 500;           // settle time before welding
    
    static constexpr int kSubscriberWaitTicks = 40;
    static constexpr int kSubscriberWaitMs = 50;
    static constexpr int kResetWaitMs = 20;
    static constexpr int kResetWaitTicks = 500;
    static constexpr int kStartupDetachPeriodMs = 500;
    static constexpr int kStartupDetachMaxTicks = 40;

    static constexpr const char *kAttachTopic = "/cube/attach";
    static constexpr const char *kDetachTopic = "/cube/detach";

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<MoveGroupInterface> arm_;
    std::shared_ptr<MoveGroupInterface> gripper_;
    rclcpp_action::Client<GripperCommand>::SharedPtr gripper_client_;

    rclcpp_action::Server<Motion>::SharedPtr ur5_pose_server_;
    rclcpp::CallbackGroup::SharedPtr pose_cb_group_;
    std::mutex pose_mutex_;
    std::shared_ptr<MotionGoalHandle> pose_goal_handle_;  // active pose goal

    rclcpp_action::Server<Trajectory>::SharedPtr ur5_trajectory_server_;
    rclcpp::CallbackGroup::SharedPtr trajectory_cb_group_;
    std::mutex trajectory_mutex_;
    std::shared_ptr<TrajectoryGoalHandle> trajectory_goal_handle_;  // active trajectory goal

    rclcpp::Service<Trigger>::SharedPtr ur5_reset_server_;
    rclcpp::CallbackGroup::SharedPtr reset_cb_group_;

    std::atomic<bool> robot_busy_{false};  // true while a goal is executing

    rclcpp::TimerBase::SharedPtr startup_detach_timer_;
    int startup_detach_ticks_{0};

    gz::transport::Node gz_node_;
    gz::transport::Node::Publisher attach_pub_;
    gz::transport::Node::Publisher detach_pub_;


};

#endif  // UR5_CONTROLLER_HPP
