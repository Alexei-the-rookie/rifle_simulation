//
// Created by nuaawzh on 2026/2/11.
//

#include "controller_node.h"

using namespace std::chrono_literals;

ControllerNode::ControllerNode() : Node("controller_node") {
    // Initialize ROS interfaces
    left_hip_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/left_hip_joint_controller/commands", 10);
    left_knee_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/left_knee_joint_controller/commands", 10);
    left_wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/left_wheel_joint_controller/commands", 10);

    right_hip_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/right_hip_joint_controller/commands", 10);
    right_knee_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/right_knee_joint_controller/commands", 10);
    right_wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/right_wheel_joint_controller/commands", 10);

    imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", 10, std::bind(&ControllerNode::imu_callback, this, std::placeholders::_1));

    joint_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, std::bind(&ControllerNode::joint_state_callback, this, std::placeholders::_1));

    cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, std::bind(&ControllerNode::cmd_vel_callback, this, std::placeholders::_1));

    // Debug Publisher
    debug_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>("/rifle/debug_state", 10);

    // Initialize parameters and LQR
    init_lqr();

    // Create timer (100Hz -> 10ms)
    control_timer = this->create_wall_timer(
        10ms, std::bind(&ControllerNode::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Controller Started - ANCHORED DEBUG MODE (Fix Signs)");
}

void ControllerNode::init_lqr() {
    // LQR Init retained for structure but bypassed in anchored mode
    Eigen::VectorXd q_diag(10);
    q_diag << 1, 0.1, 1, 0.1, 0.1, 0.01, 0.1, 0.01, 10.0, 1.0;
    Q = q_diag.asDiagonal();

    Eigen::VectorXd r_diag(4);
    r_diag << 1.0, 1.0, 1.0, 1.0;
    R = r_diag.asDiagonal();

    build_system_matrix();
    build_control_matrix();

    Eigen::MatrixXd P(10, 10);
    if (solveCARE(A, B, Q, R, P)) {
        K = R.inverse() * B.transpose() * P;
        lqr_initialized = true;
    } else {
        lqr_initialized = false;
    }
}

void ControllerNode::build_system_matrix() {
    A.setZero();
    A(0, 1) = 1.0; A(2, 3) = 1.0; A(4, 5) = 1.0; A(6, 7) = 1.0; A(8, 9) = 1.0;
    A(1, 0) = 374.23; A(1, 2) = -43.45;
    A(3, 0) = -43.45; A(3, 2) = 374.23;
    A(5, 0) = -904.77; A(5, 2) = 23.86;
    A(7, 0) = 23.86; A(7, 2) = -904.77;
    A(9, 0) = -23.65; A(9, 2) = -23.65; A(9, 8) = 65.33;
}

void ControllerNode::build_control_matrix() {
    B.setZero();
    B(1, 0) = 22.83; B(1, 1) = -2.65; B(1, 2) = 178.30; B(1, 3) = -83.92;
    B(3, 0) = -2.65; B(3, 1) = 22.83; B(3, 2) = -83.92; B(3, 3) = 178.30;
    B(5, 0) = -55.21; B(5, 1) = 1.46; B(5, 2) = -270.00; B(5, 3) = 46.09;
    B(7, 0) = 1.46; B(7, 1) = -55.21; B(7, 2) = 46.09; B(7, 3) = -270.00;
    B(9, 0) = -10.33; B(9, 1) = -10.33; B(9, 2) = -12.06; B(9, 3) = -12.06;
}

bool ControllerNode::solveCARE(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                               const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                               Eigen::MatrixXd &P) {
    int n = A.rows();
    Eigen::MatrixXd Z(2 * n, 2 * n);
    Eigen::MatrixXd BRinvBT = B * R.inverse() * B.transpose();
    Z.topLeftCorner(n, n) = A;
    Z.topRightCorner(n, n) = -BRinvBT;
    Z.bottomLeftCorner(n, n) = -Q;
    Z.bottomRightCorner(n, n) = -A.transpose();

    Eigen::EigenSolver<Eigen::MatrixXd> es(Z);
    if (es.info() != Eigen::Success) return false;

    Eigen::VectorXcd eigenvalues = es.eigenvalues();
    Eigen::MatrixXcd eigenvectors = es.eigenvectors();

    std::vector<int> stable_indices;
    for(int i = 0; i < 2 * n; ++i) {
        if(eigenvalues[i].real() < 0.0) stable_indices.push_back(i);
    }

    if(stable_indices.size() != static_cast<size_t>(n)) return false;

    Eigen::MatrixXcd U11(n, n);
    Eigen::MatrixXcd U21(n, n);

    for(int i = 0; i < n; ++i) {
        int idx = stable_indices[i];
        U11.col(i) = eigenvectors.block(0, idx, n, 1);
        U21.col(i) = eigenvectors.block(n, idx, n, 1);
    }

    Eigen::MatrixXcd P_complex = U21 * U11.inverse();
    P = P_complex.real();
    return true;
}

void ControllerNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    acc_x = msg->linear_acceleration.x;
    acc_y = msg->linear_acceleration.y;
    acc_z = msg->linear_acceleration.z;

    double x = msg->orientation.x;
    double y = msg->orientation.y;
    double z = msg->orientation.z;
    double w = msg->orientation.w;

    double sinr_cosp = 2 * (w * x + y * z);
    double cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    double sinp = 2 * (w * y - z * x);
    if (std::abs(sinp) >= 1) theta_b = std::copysign(M_PI / 2, sinp);
    else theta_b = std::asin(sinp);

    double siny_cosp = 2 * (w * z + x * y);
    double cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);

    roll_vel = msg->angular_velocity.x;
    pitch_vel = msg->angular_velocity.y;
    yaw_vel = msg->angular_velocity.z;

    dtheta_b = pitch_vel;
}

void ControllerNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg->name.empty()) return;

    std::map<std::string, int> name_map;
    for (size_t i = 0; i < msg->name.size(); ++i) {
        name_map[msg->name[i]] = i;
    }

    auto get_idx = [&](const std::string &name) -> int {
        if (name_map.find(name) != name_map.end()) return name_map[name];
        return -1;
    };

    if (!wheel_offsets_initialized) {
        int idx_wl = get_idx("left_wheel_joint");
        int idx_wr = get_idx("right_wheel_joint");
        if (idx_wl != -1 && idx_wr != -1) {
            theta_wl_offset = msg->position[idx_wl];
            theta_wr_offset = -msg->position[idx_wr];
            wheel_offsets_initialized = true;
        }
    }

    // Kinematics - Corrected
    // Left Hip: +Y axis. Origin Pitch -0.6.
    // To be vertical (0), Physical_Angle = -0.6 + pos = 0 => pos must be +0.6.
    // We want Virtual_Angle = 0 when pos = +0.6.
    // So theta_virt = pos - 0.6.
    int idx = get_idx("left_hip_joint");
    if (idx != -1) {
        theta_bl_joint_pos = msg->position[idx] - 0.6;
        dtheta_bl_joint_vel = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }

    // Left Knee: -Y axis. q_virt (angle) = 1.2 - q_j. (q_j decreases -> q_virt increases).
    // This seems to imply q_j=0 is bent, q_j=1.2 is straight?
    // URDF: Knee limit -3 to 3.
    // If Right Knee works with 1.2 - pos. Left should be same?
    // URDF Left Knee axis "0 -1 0". Right Knee axis "0 -1 0" (mirrored).
    // Mirror factor is 1 for Left.
    // Left Knee Axis: 0 -1 0.
    // Right Knee Axis: 0 -1 0. (Mirrored of -1??)
    // leg xacro: <axis xyz="0 -1 0"/> CONSTANT. Not mirrored.
    // So Left and Right Knees are Identical mechanically.
    // So Left Logic should match Right Logic exactly.
    idx = get_idx("left_knee_joint");
    if (idx != -1) {
        theta_kl = 1.2 - msg->position[idx];
        dtheta_kl = msg->velocity.size() > (size_t)idx ? -msg->velocity[idx] : 0.0;
    }

    // Right Hip: -Y axis. Origin Pitch -0.6.
    // To be vertical (0), Physical_Angle = -0.6 - pos = 0 => pos must be -0.6.
    // We want Virtual_Angle = 0 when pos = -0.6.
    // Right Hip: -Y axis. Origin Pitch -0.6.
    // Reverting to symmetric logic with Left Leg (assuming URDF/Hardware handles axis mirroring).
    // Left was: pos - 0.6. Right is likely: pos + 0.6 (due to mounting) but same directionality.
    // Removing manual inversion (-pos) and PI offset.
    idx = get_idx("right_hip_joint");
    if (idx != -1) {
        theta_br_joint_pos = msg->position[idx] + 0.6;
        dtheta_br_joint_vel = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }

    // Right Knee:
    // Matching Left Leg Logic exactly: q_virt = 1.2 - q_j.
    idx = get_idx("right_knee_joint");
    if (idx != -1) {
        theta_kr = 1.2 - msg->position[idx];
        dtheta_kr = msg->velocity.size() > (size_t)idx ? -msg->velocity[idx] : 0.0;
    }

    // Wheels - Locked in anchor mode
    idx = get_idx("right_wheel_joint");
    if (idx != -1) {
        theta_wr = msg->position[idx] - theta_wr_offset;
        dtheta_wr = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }
    idx = get_idx("left_wheel_joint");
    if (idx != -1) {
        theta_wl = msg->position[idx] - theta_wl_offset;
        dtheta_wl = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }
}

void ControllerNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    (void)msg;
}

void ControllerNode::update_virtual_leg_states() {
    double l1 = l_thigh;
    double l2 = l_shank;

    auto calc_leg = [&](double q1, double q2, double dq1, double dq2, double &L, double &th, double &DL, double &dth, const char* name) {
        (void)name;
        // Geometric Resolution (Triangle Solution) / Forward Kinematics
        double x = l1 * std::sin(q1) + l2 * std::sin(q1 + q2);
        double z = -l1 * std::cos(q1) - l2 * std::cos(q1 + q2);
        L = std::sqrt(x * x + z * z);
        th = std::atan2(-x, -z);

        // Debug output for geometry check
        // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
        //     "Leg %s: q1=%.2f, q2=%.2f -> x=%.3f, z=%.3f, L=%.3f, th=%.3f",
        //     name, q1, q2, x, z, L, th);

        Eigen::Matrix2d J = compute_virtual_jacobian(q1, q2);
        Eigen::Vector2d dq(dq1, dq2);
        Eigen::Vector2d v = J * dq;
        DL = v(0);
        dth = v(1);
    };

    calc_leg(theta_bl_joint_pos, theta_kl, dtheta_bl_joint_vel, dtheta_kl, L_virtual_l, theta_bl, DL_virtual_l, dtheta_bl, "Left");
    calc_leg(theta_br_joint_pos, theta_kr, dtheta_br_joint_vel, dtheta_kr, L_virtual_r, theta_br, DL_virtual_r, dtheta_br, "Right");
}

Eigen::Matrix2d ControllerNode::compute_virtual_jacobian(double q1, double q2) {
    double l1 = l_thigh;
    double l2 = l_shank;
    double s1 = std::sin(q1), c1 = std::cos(q1);
    double s12 = std::sin(q1 + q2), c12 = std::cos(q1 + q2);

    double x = l1 * s1 + l2 * s12;
    double z = -l1 * c1 - l2 * c12;
    double L2 = x * x + z * z;
    double L = std::sqrt(L2);

    double dxdq1 = l1 * c1 + l2 * c12;
    double dxdq2 = l2 * c12;
    double dzdq1 = l1 * s1 + l2 * s12;
    double dzdq2 = l2 * s12;

    Eigen::Matrix2d J;
    J << (x * dxdq1 + z * dzdq1) / L, (x * dxdq2 + z * dzdq2) / L,
         (z * dxdq1 - x * dzdq1) / L2, (z * dxdq2 - x * dzdq2) / L2;
    return J;
}

void ControllerNode::get_state_vector(Eigen::VectorXd &state) {
    update_virtual_leg_states();
    state.resize(10);
    state << theta_bl, dtheta_bl, theta_br, dtheta_br,
             theta_wl, dtheta_wl, theta_wr, dtheta_wr,
             theta_b, dtheta_b;
}

void ControllerNode::lqr_control(const Eigen::VectorXd &state) {
    // --- FORCE ANCHORED TEST MODE ---
    double target_L = 0.176;
    double target_Th = 0.0; // Vertically down

    // 1. Wheels -> Locked to 0
    cmd_wheel_torque_l = 0.0;
    cmd_wheel_torque_r = 0.0;

    // 2. PD Control for Virtual Leg
    // KP/KD for Length (N/m)
    double kp_L = 2000.0;
    double kd_L = 100.0;

    // KP/KD for Angle (Nm/rad)
    double kp_th = 200.0;
    double kd_th = 5.0;

    // Forces
    double F_l = kp_L * (target_L - L_virtual_l) + kd_L * (0.0 - DL_virtual_l);
    double F_r = kp_L * (target_L - L_virtual_r) + kd_L * (0.0 - DL_virtual_r);

    double T_l = kp_th * (target_Th - theta_bl) + kd_th * (0.0 - dtheta_bl);
    double T_r = kp_th * (target_Th - theta_br) + kd_th * (0.0 - dtheta_br);

    // Gravity Compensation
    double F_gravity = (m_b * g) / 2.0;
    F_l += F_gravity;
    F_r += F_gravity;

    // Singularity Kick
    double singularity_threshold = 0.510;
    double extra_knee_l = 0.0;
    double extra_knee_r = 0.0;
    if (L_virtual_l > singularity_threshold) extra_knee_l = -5.0; // Negative torque to bend knee (decrease pos)
    if (L_virtual_r > singularity_threshold) extra_knee_r = -5.0;

    // Map to Joints
    Eigen::Vector2d force_l(F_l, T_l);
    Eigen::Matrix2d J_l = compute_virtual_jacobian(theta_bl_joint_pos, theta_kl);
    Eigen::Vector2d tau_l = J_l.transpose() * force_l;

    Eigen::Vector2d force_r(F_r, T_r);
    Eigen::Matrix2d J_r = compute_virtual_jacobian(theta_br_joint_pos, theta_kr);
    Eigen::Vector2d tau_r = J_r.transpose() * force_r;

    // Output with Corrected Signs
    // Left Hip (dq_v = -dq_j) -> -1
    // Instability Analysis revealed -1.0 leads to positive feedback for Hip. Flipping to 1.0.
    cmd_hip_torque_l = 1.0 * tau_l(0);
    // Left Knee (dq_v = -dq_j) -> -1
    cmd_knee_torque_l = -1.0 * tau_l(1) + extra_knee_l;

    // Right Hip (dq_v = +dq_j) -> +1
    // Matched Left Leg Logic: 1.0 * tau.
    cmd_hip_torque_r = 1.0 * tau_r(0);
    // Right Knee (dq_v = -dq_j) -> -1
    // Matched Left Leg Logic: -1.0 * tau.
    cmd_knee_torque_r = -1.0 * tau_r(1) + extra_knee_r;

    limit_torques();

    // Debug
    Eigen::VectorXd u_debug(4);
    u_debug << F_l, T_l, F_r, T_r;
    Eigen::VectorXd ref(10);
    ref.setZero(); ref(0) = target_Th; ref(2) = target_Th;
    publish_debug_data(state, ref, u_debug);
}

void ControllerNode::publish_debug_data(const Eigen::VectorXd &state, const Eigen::VectorXd &ref, const Eigen::VectorXd &u) {
    if (debug_pub->get_subscription_count() == 0) return;
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(this->now().seconds());
    for(int i=0; i<10; ++i) msg.data.push_back(state(i));
    for(int i=0; i<10; ++i) msg.data.push_back(ref(i));
    for(int i=0; i<4; ++i) msg.data.push_back(u(i));
    msg.data.push_back(cmd_hip_torque_l);
    msg.data.push_back(cmd_knee_torque_l);
    msg.data.push_back(cmd_wheel_torque_l);
    msg.data.push_back(cmd_hip_torque_r);
    msg.data.push_back(cmd_knee_torque_r);
    msg.data.push_back(cmd_wheel_torque_r);
    msg.data.push_back(L_virtual_l);
    msg.data.push_back(L_virtual_r);
    debug_pub->publish(msg);
}

void ControllerNode::fallback_pd_control(const Eigen::VectorXd &state) {
   (void)state;
}

void ControllerNode::limit_torques() {
    auto clip = [&](double val) -> double {
        if (std::isnan(val) || std::isinf(val)) return 0.0;
        return std::clamp(val, -max_torque, max_torque);
    };
    cmd_wheel_torque_l = clip(cmd_wheel_torque_l);
    cmd_wheel_torque_r = clip(cmd_wheel_torque_r);
    cmd_hip_torque_l = clip(cmd_hip_torque_l);
    cmd_hip_torque_r = clip(cmd_hip_torque_r);
    cmd_knee_torque_l = clip(cmd_knee_torque_l);
    cmd_knee_torque_r = clip(cmd_knee_torque_r);
}

void ControllerNode::publish_joint_command(rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub, double value) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(value);
    pub->publish(msg);
}

void ControllerNode::get_ref_state_vector(Eigen::VectorXd &ref_state) { (void)ref_state; }
void ControllerNode::check_safety_and_limit() {}
void ControllerNode::validate_lqr() {}
bool ControllerNode::check_all_controllers_active() { return true; }

void ControllerNode::control_loop() {
    // UNCONDITIONAL EXECUTION
    Eigen::VectorXd state;
    get_state_vector(state);
    lqr_control(state);

    publish_joint_command(left_wheel_pub, cmd_wheel_torque_l);
    publish_joint_command(right_wheel_pub, cmd_wheel_torque_r);
    publish_joint_command(left_hip_pub, cmd_hip_torque_l);
    publish_joint_command(right_hip_pub, cmd_hip_torque_r);
    publish_joint_command(left_knee_pub, cmd_knee_torque_l);
    publish_joint_command(right_knee_pub, cmd_knee_torque_r);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

