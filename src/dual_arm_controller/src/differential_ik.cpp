#include "dual_arm_controller/differential_ik.hpp"

DifferentialIK::DifferentialIK() : Node("differential_ik")
{
    server_ = this->create_service<dual_arm_interfaces::srv::DifferentialIK>(
        "compute_differential_ik",
        std::bind(&DifferentialIK::callbackComputeDifferentialIK, this, _1, _2));
}

void DifferentialIK::callbackComputeDifferentialIK(const dual_arm_interfaces::srv::DifferentialIK::Request::SharedPtr request, const dual_arm_interfaces::srv::DifferentialIK::Response::SharedPtr response)
{
    const auto &q = request->joint_positions;

    // FR3 has 7 joints so anything else is invalid
    if (q.size() != 7)
    {
        response->success = false;
        response->message = "Expected 7 joint positions, got " + std::to_string(q.size());
        return;
    }

    // Build each joint transform from the FR3 modified DH parameters
    Eigen::Matrix4d T01 = getDHMatrix(0.0, 0.0, 0.333, q[0]);
    Eigen::Matrix4d T12 = getDHMatrix(0.0, -M_PI / 2.0, 0.0, q[1]);
    Eigen::Matrix4d T23 = getDHMatrix(0.0, M_PI / 2.0, 0.316, q[2]);
    Eigen::Matrix4d T34 = getDHMatrix(0.0825, M_PI / 2.0, 0.0, q[3]);
    Eigen::Matrix4d T45 = getDHMatrix(-0.0825, -M_PI / 2.0, 0.384, q[4]);
    Eigen::Matrix4d T56 = getDHMatrix(0.0, M_PI / 2.0, 0.0, q[5]);
    Eigen::Matrix4d T67 = getDHMatrix(0.088, M_PI / 2.0, 0.0, q[6]);
    Eigen::Matrix4d T7F = getDHMatrix(0.0, 0.0, 0.107, 0.0);

    // Chain the transforms to get each frame in the base frame
    Eigen::Matrix4d T02 = T01 * T12;
    Eigen::Matrix4d T03 = T02 * T23;
    Eigen::Matrix4d T04 = T03 * T34;
    Eigen::Matrix4d T05 = T04 * T45;
    Eigen::Matrix4d T06 = T05 * T56;
    Eigen::Matrix4d T07 = T06 * T67;
    Eigen::Matrix4d T0F = T07 * T7F;

    // Fixed transform from the flange to the camera optical frame
    Eigen::Matrix4d T_FC;
    T_FC << 0.0, -1.0, 0.0,  0.0625,
            1.0,  0.0, 0.0, -0.0325,
            0.0,  0.0, 1.0,  0.0106,
            0.0,  0.0, 0.0,  1.0;

    Eigen::Matrix4d T0C = T0F * T_FC;  // base -> camera optical (end-effector)

    // Jacobian maps joint velocities to camera velocity
    Eigen::Matrix<double, 6, 7> J = getJacobian(T01, T02, T03, T04, T05, T06, T07, T0C);
    Eigen::Matrix<double, 7, 6> J_t = J.transpose();

    Eigen::Matrix<double, 6, 6> JJ_t = J * J_t;

    // Near a singularity the arm cannot move freely so bail out
    Eigen::FullPivLU<Eigen::Matrix<double, 6, 6>> lu(JJ_t);
    if (!lu.isInvertible())
    {
        response->success = false;
        response->message = "Singular configuration: Jacobian is not invertible";
        return;
    }

    Eigen::Matrix<double, 6, 6> JJ_t_inv = lu.inverse();

    // Right pseudo inverse to solve for joint velocities
    Eigen::Matrix<double, 7, 6> J_pinv = J_t * JJ_t_inv;

    Eigen::Matrix3d R0C = T0C.block<3, 3>(0, 0);

    // Requested velocity comes in the camera frame so rotate it into the base frame
    Eigen::Vector3d v_cam(request->vx, request->vy, request->vz);
    Eigen::Vector3d w_cam(request->wx, request->wy, request->wz);

    Eigen::Matrix<double, 6, 1> desired_velocity;
    desired_velocity.head<3>() = R0C * v_cam;
    desired_velocity.tail<3>() = R0C * w_cam;

    // Primary task, joint velocities that produce the desired camera motion
    Eigen::Matrix<double, 7, 1> q_dot = J_pinv * desired_velocity;

    static const Eigen::Matrix<double, 7, 1> q_ready = (Eigen::Matrix<double, 7, 1>() << 0.0, -0.7854, 0.0, -2.3562, 0.0, 3.14, 0.0).finished();
    static constexpr double kPostureGain = 0.5;

    Eigen::Matrix<double, 7, 1> q_cur;

    for (size_t i = 0; i < 7; ++i)
        q_cur(i) = q[i];

    // Secondary task, use the extra joint to drift back toward the ready pose without disturbing the camera
    Eigen::Matrix<double, 7, 7> null_proj = Eigen::Matrix<double, 7, 7>::Identity() - J_pinv * J;

    q_dot += null_proj * (kPostureGain * (q_ready - q_cur));

    // Guard against NaN or Inf that can appear right at a singularity
    if (!q_dot.allFinite())
    {
        response->success = false;
        response->message = "Computed joint velocities are non-finite (near singularity)";
        return;
    }

    for (size_t i = 0; i < 7; ++i)
    {
        response->joint_velocities[i] = q_dot(i);
    }

    response->success = true;
    response->message = "Differential IK computed successfully";
}

Eigen::Matrix<double, 6, 7> DifferentialIK::getJacobian(
    const Eigen::Matrix4d &T01, const Eigen::Matrix4d &T02, const Eigen::Matrix4d &T03,
    const Eigen::Matrix4d &T04, const Eigen::Matrix4d &T05, const Eigen::Matrix4d &T06,
    const Eigen::Matrix4d &T07, const Eigen::Matrix4d &T0E)
{
    const Eigen::Matrix4d T0i[7] = {T01, T02, T03, T04, T05, T06, T07};

    // Tool point we want to control, the camera origin in the base frame
    Eigen::Vector3d o_tcp = T0E.block<3,1>(0,3);

    Eigen::Matrix<double, 6, 7> J;

    // One column per joint
    for (int i = 0; i < 7; ++i)
    {
        Eigen::Vector3d zi = T0i[i].block<3,1>(0,2);  // joint axis in base frame
        Eigen::Vector3d oi = T0i[i].block<3,1>(0,3);  // joint origin in base frame

        Eigen::Matrix<double, 6, 1> col;
        col.head<3>() = zi.cross(o_tcp - oi);  // linear part
        col.tail<3>() = zi;                    // angular part
        J.col(i) = col;
    }

    return J;
}

// Standard modified DH transform for one joint
Eigen::Matrix4d DifferentialIK::getDHMatrix(double a, double alpha, double d, double theta)
{
    Eigen::Matrix4d transformation;

    transformation << std::cos(theta), -std::sin(theta), 0.0, a,
                  std::sin(theta)*std::cos(alpha), std::cos(theta)*std::cos(alpha), -std::sin(alpha), -d*std::sin(alpha),
                  std::sin(theta)*std::sin(alpha), std::cos(theta)*std::sin(alpha), std::cos(alpha), d*std::cos(alpha),
                  0.0, 0.0, 0.0, 1.0;

    return transformation;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc,argv);
    auto node = std::make_shared<DifferentialIK>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}