#include "dual_arm_gui/robot_control_gui.hpp"
#include "ui_robot_control_gui.h"

#include <QApplication>

#include <thread>

RobotControlGUI::RobotControlGUI(rclcpp::Node::SharedPtr node, QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::RobotControlGUI)
    , node_(std::move(node))
{
    ui->setupUi(this);

    // Wire up the action and service clients that talk to the two robot controllers
    ur5_pose_client_ = rclcpp_action::create_client<Motion>(node_, "/ur5/pose_server");
    ur5_trajectory_client_ = rclcpp_action::create_client<Trajectory>(node_, "/ur5/trajectory_server");
    ur5_reset_client_ = node_->create_client<Trigger>("/ur5/reset");
    fr3_servoing_client_ = node_->create_client<SetBool>("/fr3/set_visual_servoing");
    fr3_reset_client_ = node_->create_client<Trigger>("/fr3/reset");
}

RobotControlGUI::~RobotControlGUI()
{
    delete ui;
}

// One button toggles between pick and drop based on its checked state
void RobotControlGUI::on_pick_drop_btn_clicked(bool checked)
{
    ui->pick_drop_btn->setText(checked ? "DROP OBJECT" : "PICK OBJECT");
    sendMotionGoal(checked ? Motion::Goal::PICK : Motion::Goal::DROP);
}

// Enable or disable the motion
void RobotControlGUI::setMotionButtonsEnabled(bool enabled)
{
    QMetaObject::invokeMethod(this, [this, enabled]()
    {
        ui->pick_drop_btn->setEnabled(enabled);
        ui->trajectory_btn->setEnabled(enabled);
    });
}

void RobotControlGUI::sendMotionGoal(uint8_t command)
{
    if (!ur5_pose_client_->action_server_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "UR5 pose_server not available");
        return;
    }

    Motion::Goal goal;
    goal.command = command;

    rclcpp_action::Client<Motion>::SendGoalOptions options;

    // If the controller rejects the goal re enable the buttons
    options.goal_response_callback = [this](rclcpp_action::ClientGoalHandle<Motion>::SharedPtr handle)
    {
        if (!handle)
        {
            RCLCPP_WARN(node_->get_logger(), "Motion goal rejected by UR5 pose_server");
            setMotionButtonsEnabled(true);
        }
    };

    // Re enable the buttons once the motion finishes
    options.result_callback = [this](const rclcpp_action::ClientGoalHandle<Motion>::WrappedResult &result)
    {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
            RCLCPP_INFO(node_->get_logger(), "Motion done: %s", result.result->message.c_str());
        else
            RCLCPP_WARN(node_->get_logger(), "Motion did not succeed: %s",
                        result.result ? result.result->message.c_str() : "no result");

        setMotionButtonsEnabled(true);
    };

    // Lock the buttons while the motion runs so we cannot queue a second goal
    setMotionButtonsEnabled(false);
    ur5_pose_client_->async_send_goal(goal, options);
}

void RobotControlGUI::on_trajectory_btn_clicked(bool checked)
{
    ui->trajectory_btn->setText(checked ? "STOP TRAJECTORY" : "START TRAJECTORY");

    if (checked)
        startTrajectory();
    else
        stopTrajectory();
}

// Put the trajectory button back to its idle start state
void RobotControlGUI::resetTrajectoryButton()
{
    QMetaObject::invokeMethod(this, [this]()
    {
        ui->trajectory_btn->setChecked(false);
        ui->trajectory_btn->setText("START TRAJECTORY");
        ui->trajectory_btn->setEnabled(true);
        ui->pick_drop_btn->setEnabled(true);
    });
}

void RobotControlGUI::startTrajectory()
{
    if (!ur5_trajectory_client_->action_server_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "UR5 trajectory_server not available");
        resetTrajectoryButton();
        return;
    }

    // Ask the controller to trace the demo shapes twenty times
    Trajectory::Goal goal;
    goal.iterations = 20;

    rclcpp_action::Client<Trajectory>::SendGoalOptions options;

    options.goal_response_callback = [this](rclcpp_action::ClientGoalHandle<Trajectory>::SharedPtr handle)
    {
        if (!handle)
        {
            RCLCPP_WARN(node_->get_logger(), "Trajectory goal rejected by UR5 trajectory_server");
            resetTrajectoryButton();
            return;
        }

        // Keep the handle so the stop button can cancel this goal later
        trajectory_goal_handle_ = handle;
    };

    options.result_callback = [this](const rclcpp_action::ClientGoalHandle<Trajectory>::WrappedResult &result)
    {
        switch (result.code)
        {
        case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(node_->get_logger(), "Trajectory done: %s", result.result->message.c_str());
            break;
        case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(node_->get_logger(), "Trajectory canceled");
            break;
        default:
            RCLCPP_WARN(node_->get_logger(), "Trajectory did not succeed: %s",
                        result.result ? result.result->message.c_str() : "no result");
            break;
        }

        trajectory_goal_handle_.reset();

        resetTrajectoryButton();
    };

    ui->pick_drop_btn->setEnabled(false);
    ur5_trajectory_client_->async_send_goal(goal, options);
}

// Cancel the running trajectory if there is one
void RobotControlGUI::stopTrajectory()
{
    if (!trajectory_goal_handle_)
        return;

    ui->trajectory_btn->setEnabled(false);
    ur5_trajectory_client_->async_cancel_goal(trajectory_goal_handle_);
}

// Toggle FR3 visual servoing on or off through the controller service
void RobotControlGUI::on_servoing_btn_clicked(bool checked)
{
    ui->servoing_btn->setText(checked ? "STOP VISUAL SERVOING" : "START VISUAL SERVOING");

    if (!fr3_servoing_client_->service_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "FR3 set_visual_servoing service not available");
        return;
    }

    auto request = std::make_shared<SetBool::Request>();
    request->data = checked;

    // Enabling runs the ready-pose move server-side, so this can take seconds to return.
    ui->servoing_btn->setEnabled(false);

    fr3_servoing_client_->async_send_request(
        request,
        [this](rclcpp::Client<SetBool>::SharedFuture future)
        {
            auto response = future.get();
            if (response->success)
                RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
            else
                RCLCPP_WARN(node_->get_logger(), "Visual servoing switch failed: %s",
                            response->message.c_str());

            QMetaObject::invokeMethod(this, [this]() { ui->servoing_btn->setEnabled(true); });
        });
}

void RobotControlGUI::on_reset_ur5_btn_clicked()
{
    resetUR5();
}

// Send the UR5 back home and reset every button tied to it
void RobotControlGUI::resetUR5()
{
    if (!ur5_reset_client_->service_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "UR5 reset service not available");
        return;
    }

    setMotionButtonsEnabled(false);
    ui->reset_ur5_btn->setEnabled(false);

    ur5_reset_client_->async_send_request(
        std::make_shared<Trigger::Request>(),
        [this](rclcpp::Client<Trigger>::SharedFuture future)
        {
            auto response = future.get();
            if (response->success)
                RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
            else
                RCLCPP_WARN(node_->get_logger(), "UR5 reset failed: %s", response->message.c_str());

            trajectory_goal_handle_.reset();
            resetTrajectoryButton();

            QMetaObject::invokeMethod(this, [this]()
            {
                ui->reset_ur5_btn->setEnabled(true);
            });
        });
}

void RobotControlGUI::on_reset_fr3_btn_clicked()
{
    resetFR3();
}

// Send the FR3 back to its ready pose and reset the servoing button
void RobotControlGUI::resetFR3()
{
    if (!fr3_reset_client_->service_is_ready())
    {
        RCLCPP_WARN(node_->get_logger(), "FR3 reset service not available");
        return;
    }

    ui->servoing_btn->setEnabled(false);
    ui->reset_fr3_btn->setEnabled(false);

    fr3_reset_client_->async_send_request(
        std::make_shared<Trigger::Request>(),
        [this](rclcpp::Client<Trigger>::SharedFuture future)
        {
            auto response = future.get();
            if (response->success)
                RCLCPP_INFO(node_->get_logger(), "%s", response->message.c_str());
            else
                RCLCPP_WARN(node_->get_logger(), "FR3 reset failed: %s", response->message.c_str());

            QMetaObject::invokeMethod(this, [this]()
            {
                ui->servoing_btn->setChecked(false);
                ui->servoing_btn->setText("START VISUAL SERVOING");
                ui->servoing_btn->setEnabled(true);
                ui->reset_fr3_btn->setEnabled(true);
            });
        });
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>("robot_control_gui");

    QApplication app(argc, argv);
    RobotControlGUI window(node);

    // Spin ROS on its own thread so the Qt event loop stays responsive
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    window.show();
    app.exec();

    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();

    return 0;
}
