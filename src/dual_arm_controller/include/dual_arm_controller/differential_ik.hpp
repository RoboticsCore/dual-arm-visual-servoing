#include "rclcpp/rclcpp.hpp"
#include "dual_arm_interfaces/srv/differential_ik.hpp"
#include <Eigen/Dense>
#include <cmath>
#include <array>

using namespace std::placeholders;

// Service node that turns a desired camera velocity into FR3 joint velocities.
class DifferentialIK: public rclcpp::Node
{
public:
    // Advertise the compute_differential_ik service.
    DifferentialIK();

private:

    // Solve for joint velocities that produce the requested camera velocity.
    void callbackComputeDifferentialIK(const dual_arm_interfaces::srv::DifferentialIK::Request::SharedPtr request, const dual_arm_interfaces::srv::DifferentialIK::Response::SharedPtr response);

    // Build one modified DH transform for a joint.
    Eigen::Matrix4d getDHMatrix(double a, double alpha, double d, double theta);

    // Modified-DH geometric Jacobian: joint i's axis/origin come from its own frame
    // T0i (after joint i's transform), not the previous frame. T0E is the tool point.
    Eigen::Matrix<double, 6, 7> getJacobian(
        const Eigen::Matrix4d &T01, const Eigen::Matrix4d &T02, const Eigen::Matrix4d &T03,
        const Eigen::Matrix4d &T04, const Eigen::Matrix4d &T05, const Eigen::Matrix4d &T06,
        const Eigen::Matrix4d &T07, const Eigen::Matrix4d &T0E);

    rclcpp::Service<dual_arm_interfaces::srv::DifferentialIK>::SharedPtr server_;
};