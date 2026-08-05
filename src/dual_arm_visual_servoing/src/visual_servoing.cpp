#include "dual_arm_visual_servoing/visual_servoing.hpp"

using namespace std::placeholders;

VisualServoing::VisualServoing() : Node("visual_servoing")
{
    // Subscribe to the mode flag, joint states and camera feed, publish velocity commands
    visual_servoing_sub_ = this->create_subscription<std_msgs::msg::Bool>("visual_servoing", 10, std::bind(&VisualServoing::visualServoingCallback, this, _1));

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10, std::bind(&VisualServoing::jointStateCallback, this, _1));

    velocity_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "fr3_arm_velocity_controller/commands", 10);

    camera_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>("/camera/image_raw", 10, std::bind(&VisualServoing::processImage, this, _1));

    ik_client_ = this->create_client<DifferentialIK>("compute_differential_ik");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

// Turns tracking on or off when the controller flips the mode
void VisualServoing::visualServoingCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
    if(visual_servoing_enabled == msg->data)
        return;

    visual_servoing_enabled = msg->data;

    if(visual_servoing_enabled)
    {
        // Capture the current camera orientation as the one to hold while tracking.
        ref_orientation_set_ = false;
        
        try
        {
            auto tf = tf_buffer_->lookupTransform(kBaseFrame, kCameraFrame, tf2::TimePointZero);
            tf2::Quaternion q(tf.transform.rotation.x, tf.transform.rotation.y,
                              tf.transform.rotation.z, tf.transform.rotation.w);
            ref_orientation_ = tf2::Matrix3x3(q);
            ref_orientation_set_ = true;
        }
        catch (const tf2::TransformException &e)
        {
            RCLCPP_WARN(this->get_logger(),
                        "Could not capture reference orientation: %s (will retry on first frame)", e.what());
        }
    }
    else
    {
        // Stopping so send a zero command to bring the arm to rest
        ref_orientation_set_ = false;
        publishZeroVelocity();
    }
}

// Cache the seven FR3 joint angles which the IK service needs each cycle
void VisualServoing::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::array<double, 7> q{};
    int found = 0;

    // Joint states can arrive in any order so match each one by name
    for (size_t j = 0; j < 7; ++j)
    {
        for (size_t i = 0; i < msg->name.size(); ++i)
        {
            if (msg->name[i] == kJointNames[j])
            {
                if (i < msg->position.size())
                {
                    q[j] = msg->position[i];
                    ++found;
                }
                break;
            }
        }
    }

    if (found != 7)
        return;  // partial message (e.g. gripper-only), ignore

    std::lock_guard<std::mutex> lock(joint_mutex_);
    joint_positions_ = q;
    joint_positions_ready_ = true;
}

// Work out the angular velocity that keeps the camera pointing the way it started
bool VisualServoing::orientationHold(double &wx, double &wy, double &wz)
{
    wx = wy = wz = 0.0;

    // First good frame after enabling just captures the reference and holds still
    if (!ref_orientation_set_)
    {
        try
        {
            auto tf = tf_buffer_->lookupTransform(kBaseFrame, kCameraFrame, tf2::TimePointZero);
            tf2::Quaternion q(tf.transform.rotation.x, tf.transform.rotation.y,
                              tf.transform.rotation.z, tf.transform.rotation.w);
            ref_orientation_ = tf2::Matrix3x3(q);
            ref_orientation_set_ = true;
        }
        catch (const tf2::TransformException &)
        {
            return false;
        }
        return true;
    }

    tf2::Matrix3x3 R_cur;
    
    try
    {
        auto tf = tf_buffer_->lookupTransform(kBaseFrame, kCameraFrame, tf2::TimePointZero);
        tf2::Quaternion q(tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w);
        R_cur = tf2::Matrix3x3(q);
    }
    catch (const tf2::TransformException &)
    {
        return false;
    }

    // Rotation from where we are now back to the reference
    tf2::Matrix3x3 R_err = R_cur.transpose() * ref_orientation_;
    tf2::Quaternion q_err;
    R_err.getRotation(q_err);

    // Turn that error into an axis angle and drive it back proportionally
    tf2::Vector3 axis = q_err.getAxis();
    double angle = q_err.getAngle();
    if (angle > M_PI) angle -= 2.0 * M_PI;

    tf2::Vector3 w = axis * (kOrientationGain * angle);
    wx = w.x();
    wy = w.y();
    wz = w.z();
    return true;
}

// Bundle the current joints and desired camera velocity then ask the IK service for joint velocities
void VisualServoing::requestJointVelocities(double vx, double vy, double vz)
{
    if (!ik_client_->service_is_ready())
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Differential IK service not available");
        return;
    }

    auto request = std::make_shared<DifferentialIK::Request>();

    {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        if (!joint_positions_ready_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "No joint states received yet");
            return;
        }
        for (size_t i = 0; i < 7; ++i)
            request->joint_positions[i] = joint_positions_[i];
    }

    // Add the orientation correction on top of the translation command
    double wx = 0.0, wy = 0.0, wz = 0.0;
    orientationHold(wx, wy, wz);

    request->vx = vx;
    request->vy = vy;
    request->vz = vz;
    request->wx = wx;
    request->wy = wy;
    request->wz = wz;

    ik_client_->async_send_request(
        request,
        [this](rclcpp::Client<DifferentialIK>::SharedFuture future)
        {
            auto response = future.get();
            // If IK failed stop moving rather than send stale commands
            if (!response->success)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "Differential IK failed: %s", response->message.c_str());
                publishZeroVelocity();
                return;
            }

            // Forward the joint velocities straight to the velocity controller
            std_msgs::msg::Float64MultiArray cmd;
            cmd.data.assign(response->joint_velocities.begin(), response->joint_velocities.end());
            velocity_cmd_pub_->publish(cmd);
        });
}

void VisualServoing::publishZeroVelocity()
{
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(7, 0.0);
    velocity_cmd_pub_->publish(cmd);
}

// Show the annotated frame in a local window
void VisualServoing::publishOverlay(const cv::Mat &frame)
{
    cv::imshow("visual_servoing", frame);
    cv::waitKey(1);
}

// Main loop, find the marker and turn its offset from centre into a velocity command
void VisualServoing::processImage(const sensor_msgs::msg::Image::SharedPtr image)
{
    // Convert the ROS image into an OpenCV frame we can work with
    cv_bridge::CvImagePtr cv_ptr;

    try
    {
        cv_ptr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
    }
    catch (const cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }

    cv::Mat &frame = cv_ptr->image;

    // When disabled just pass the plain camera feed through
    if (!visual_servoing_enabled)
    {
        publishOverlay(frame);
        return;
    }

    // Look for the aruco marker on the target
    std::vector<int> marker_ids;
    std::vector<std::vector<cv::Point2f>> marker_corners;

    cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);

    cv::aruco::ArucoDetector detector(dictionary);
    detector.detectMarkers(frame, marker_corners, marker_ids);

    // No marker in view so hold still until it comes back
    if (marker_ids.empty())
    {
        cv::putText(frame, "Object lost", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 255), 2);
        publishZeroVelocity();
    }
    else
    {
        const auto &corners = marker_corners[0];

        // Average the four corners to get the marker centre
        cv::Point2f objectCenter(0.0f, 0.0f);

        for (const auto &corner : corners)
        {
            objectCenter += corner;
        }

        objectCenter *= 0.25f;

        // Average side length stands in for distance, a bigger marker means we are closer
        double top    = cv::norm(corners[1] - corners[0]);
        double right  = cv::norm(corners[2] - corners[1]);
        double bottom = cv::norm(corners[3] - corners[2]);
        double left   = cv::norm(corners[0] - corners[3]);

        float marker_size_detected = (top + right + bottom + left) / 4.0;

        float img_height = frame.rows;
        float img_width = frame.cols;

        cv::Point2f imageCenter(img_width / 2.0f, img_height / 2.0f);

        // Error is how far the marker sits from the image centre, z from its apparent size
        float error_x = imageCenter.x - objectCenter.x;
        float error_y = imageCenter.y - objectCenter.y;
        float error_z = marker_size_detected - marker_size;

        // Normalise so the errors are roughly in the same range regardless of image size
        double ex = error_x / (img_width * 0.5);
        double ey = error_y / (img_height * 0.5);
        double ez = error_z / marker_size;

        // Close enough to centred so stop and avoid jitter
        if (std::fabs(ex) < kDeadband && std::fabs(ey) < kDeadband && std::fabs(ez) < kDeadbandDepth)
        {
            publishZeroVelocity();

            cv::putText(frame, "Centered", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
            cv::circle(frame, imageCenter, 5, cv::Scalar(255, 0, 0), -1);
            cv::circle(frame, objectCenter, 5, cv::Scalar(0, 255, 0), -1);

            publishOverlay(frame);
            return;
        }

        // Proportional command with an extra term so large errors are corrected faster
        double vx = -(kGain + kQuadGain * std::fabs(ex)) * ex;
        double vy = -(kGain + kQuadGain * std::fabs(ey)) * ey;
        double vz = -(kGain + kQuadGain * std::fabs(ez)) * ez;

        requestJointVelocities(vx, vy, vz);

        char label[160];
        std::snprintf(label, sizeof(label), "err  x:%+.2f  y:%+.2f  z:%+.2f", ex, ey, ez);
        cv::putText(frame, label, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 0, 0), 2);

        cv::line(frame, imageCenter, objectCenter, cv::Scalar(0, 0, 255), 2);
        cv::circle(frame, imageCenter, 5, cv::Scalar(255, 0, 0), -1);
        cv::circle(frame, objectCenter, 5, cv::Scalar(0, 255, 0), -1);
    }

    publishOverlay(frame);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisualServoing>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
