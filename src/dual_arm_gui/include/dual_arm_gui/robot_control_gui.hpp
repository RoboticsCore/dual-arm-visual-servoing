#ifndef ROBOT_CONTROL_GUI_H
#define ROBOT_CONTROL_GUI_H

#include <QMainWindow>

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <dual_arm_interfaces/action/motion.hpp>
#include <dual_arm_interfaces/action/trajectory.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

QT_BEGIN_NAMESPACE
namespace Ui { class RobotControlGUI; }
QT_END_NAMESPACE

using Motion = dual_arm_interfaces::action::Motion;
using Trajectory = dual_arm_interfaces::action::Trajectory;
using SetBool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;

// Qt window that drives the UR5 and FR3 controllers over ROS 2.
class RobotControlGUI : public QMainWindow
{
    Q_OBJECT

public:
    // Build the window and connect the action and service clients.
    explicit RobotControlGUI(rclcpp::Node::SharedPtr node, QWidget *parent = nullptr);
    // Tear down the Qt UI.
    ~RobotControlGUI();

private slots:
    // Toggle between sending a pick and a drop goal.
    void on_pick_drop_btn_clicked(bool checked);

    // Start or stop the trajectory demo.
    void on_trajectory_btn_clicked(bool checked);

    // Turn FR3 visual servoing on or off.
    void on_servoing_btn_clicked(bool checked);

    // Send the UR5 back home.
    void on_reset_ur5_btn_clicked();

    // Send the FR3 back to its ready pose.
    void on_reset_fr3_btn_clicked();

private:
    // Send a pick or drop goal to the UR5 pose server.
    void sendMotionGoal(uint8_t command);
    // Enable or disable the pick and trajectory buttons.
    void setMotionButtonsEnabled(bool enabled);

    // Send the trajectory goal to the UR5.
    void startTrajectory();
    // Cancel the running trajectory.
    void stopTrajectory();
    // Return the trajectory button to its idle state.
    void resetTrajectoryButton();

    // Call the UR5 reset service and refresh the buttons.
    void resetUR5();
    // Call the FR3 reset service and refresh the buttons.
    void resetFR3();

    Ui::RobotControlGUI *ui;

    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Client<Motion>::SharedPtr ur5_pose_client_;
    rclcpp_action::Client<Trajectory>::SharedPtr ur5_trajectory_client_;
    rclcpp::Client<SetBool>::SharedPtr fr3_servoing_client_;

    rclcpp_action::ClientGoalHandle<Trajectory>::SharedPtr trajectory_goal_handle_;

    rclcpp::Client<Trigger>::SharedPtr ur5_reset_client_;
    rclcpp::Client<Trigger>::SharedPtr fr3_reset_client_;
};
#endif // ROBOT_CONTROL_GUI_H
