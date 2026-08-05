#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "opencv2/opencv.hpp"
#include "opencv2/objdetect/aruco_detector.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "dual_arm_interfaces/srv/differential_ik.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

#include <array>
#include <memory>
#include <mutex>

using DifferentialIK = dual_arm_interfaces::srv::DifferentialIK;

// Tracks an aruco marker in the camera feed and drives the FR3 to keep it centred.
class VisualServoing : public rclcpp::Node
{
public:
    // Set up the subscriptions, publishers and IK client.
    VisualServoing();

private:

    // Turn tracking on or off when the controller flips the mode.
    void visualServoingCallback(const std_msgs::msg::Bool::SharedPtr msg);
    // Detect the marker and convert its offset from centre into a velocity command.
    void processImage(const sensor_msgs::msg::Image::SharedPtr image);
    // Cache the seven FR3 joint angles for the IK request.
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

    // Call the IK service and publish the returned joint velocities.
    void requestJointVelocities(double vx, double vy, double vz);
    // Work out the angular velocity that holds the starting camera orientation.
    bool orientationHold(double &wx, double &wy, double &wz);
    // Publish an all zero velocity command to stop the arm.
    void publishZeroVelocity();
    // Show the annotated frame in a local window.
    void publishOverlay(const cv::Mat &frame);

    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr visual_servoing_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_cmd_pub_;
    rclcpp::Client<DifferentialIK>::SharedPtr ik_client_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    bool visual_servoing_enabled = false;  // tracking on or off

    tf2::Matrix3x3 ref_orientation_;       // camera orientation to hold
    bool ref_orientation_set_ = false;

    float marker_size = 43;                // target marker size in pixels

    static constexpr const char *kBaseFrame = "fr3_link0";
    static constexpr const char *kCameraFrame = "camera_color_optical_frame";

    std::mutex joint_mutex_;
    std::array<double, 7> joint_positions_{};  // latest FR3 joint angles
    bool joint_positions_ready_ = false;

    // Velocity gains, linear and error scaled
    static constexpr double kGain = 0.5;
    static constexpr double kQuadGain = 0.8;

    // Stop moving once error is this small
    static constexpr double kDeadband = 0.01;
    static constexpr double kDeadbandDepth = 0.05;

    static constexpr double kOrientationGain = 1.0;

    static constexpr const char *kJointNames[7] = {
        "fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4",
        "fr3_joint5", "fr3_joint6", "fr3_joint7"};
};