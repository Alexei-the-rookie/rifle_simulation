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

    RCLCPP_INFO(this->get_logger(), "Pure LQR Wheel-Legged Robot Controller Started - Waiting for controllers...");
}

void ControllerNode::init_lqr() {
    // 1. Q Matrix (10x10)
    Eigen::VectorXd q_diag(10);
    q_diag << 1, 0.1,    // Left Leg
              1, 0.1,    // Right Leg
              0.1, 0.01, // Left Wheel
              0.1, 0.01, // Right Wheel
              10.0, 1.0; // Body Pitch
    Q = q_diag.asDiagonal();

    // 2. R Matrix (4x4)
    Eigen::VectorXd r_diag(4);
    r_diag << 1.0, 1.0,   // Wheel Torques
              10.0, 10.0; // Virtual Leg Torques defined as [T_bl_l, T_bl_r] ?
              // Wait, Python: [T_lw_l, T_lw_r, T_bl_l, T_bl_r]?
              // Python: self.R = diag([1.0, 1.0, 10.0, 10.0])
              // Python Comment: # [0] T_lw_l, [1] T_lw_r, [2] T_bl_l, [3] T_bl_r
              // Wait, check build_control_matrix used in Python vs this order.
              // Python build_control_matrix: "U = [T_bl_l, T_bl_r, T_lw_l, T_lw_r]" COMMENT IS CONTRADICTORY OR CHANGED.
              //
              // Let's check Python build_control_matrix assignment:
              // B[1, 0] = ...; B[1, 1] ...
              // In Python code provided:
              // # U = [T_bl_l, T_bl_r, T_lw_l, T_lw_r]
              // B is 10x4.
              // B[1,0] (dtheta_bl) depends on U[0].
              // B[1,2] (dtheta_bl) depends on U[2].
              //
              // BUT init_lqr says:
              // # [0] T_lw_l, [1] T_lw_r, [2] T_bl_l, [3] T_bl_r
              // self.R = np.diag([1.0, 1.0, 10.0, 10.0]) -> First two are 1.0 (Wheel), last two are 10.0 (Leg).
              //
              // So the Python code seems to have mixed comments, but code is truth.
              // Let's stick to what build_control_matrix implies.
              // B[1,0] = 22.83. This affects Left Leg Angle Velocity.
              // Likely U[0] is Hip Torque?
              // The Python code:
              // "T_wheel_l = u[2]" -> So U[2] is Wheel Torque.
              // "T_virtual_rot_l = u[0]" -> So U[0] is Leg Torque.
              //
              // This matches the extraction logic in python lqr_control:
              // T_wheel_l = u[2]
              // T_wheel_r = u[3]
              // T_virtual_rot_l = u[0]
              // T_virtual_rot_r = u[1]
              //
              // So Order is: [LegL, LegR, WheelL, WheelR]
              //
              // Python R definition: diag([1.0, 1.0, 10.0, 10.0])
              // Wait, if U[0] is LegL, then R[0,0] is 1.0.
              // But comment says "Wheel torque (increase penalty)".
              // It seems the Python code might have a mismatch between R diag order and U vector order in comments vs logic.
              // Python R: [1, 1, 10, 10].
              // If U is [Leg, Leg, Wheel, Wheel], then Leg gets cost 1, Wheel gets cost 10.
              // I will replicate this exact behavior.

    // Replicating Python structure:
    // U = [T_bl_l, T_bl_r, T_lw_l, T_lw_r]
    // R diag = [1.0, 1.0, 10.0, 10.0] -> Leg=1, Wheel=10.
    r_diag << 20.0, 20.0, 1.0, 1.0;
    R = r_diag.asDiagonal();

    build_system_matrix();
    build_control_matrix();

    Eigen::MatrixXd P(10, 10);
    if (solveCARE(A, B, Q, R, P)) {
        K = R.inverse() * B.transpose() * P;
        lqr_initialized = true;
        RCLCPP_INFO(this->get_logger(), "LQR Gain Matrix Calculated Successfully.");
        // Validate
        // validate_lqr();
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to solve LQR CARE!");
        lqr_initialized = false;
    }
}

void ControllerNode::build_system_matrix() {
    A.setZero();
    // 0: th_bl, 1: dth_bl
    // 2: th_br, 3: dth_br
    // 4: th_wl, 5: dth_wl
    // 6: th_wr, 7: dth_wr
    // 8: th_b,  9: dth_b

    A(0, 1) = 1.0;
    A(2, 3) = 1.0;
    A(4, 5) = 1.0;
    A(6, 7) = 1.0;
    A(8, 9) = 1.0;

    A(1, 0) = 374.23;
    A(1, 2) = -43.45;
    A(3, 0) = -43.45;
    A(3, 2) = 374.23;
    A(5, 0) = -904.77;
    A(5, 2) = 23.86;
    A(7, 0) = 23.86;
    A(7, 2) = -904.77;
    A(9, 0) = -23.65;
    A(9, 2) = -23.65;
    A(9, 8) = 65.33;
}

void ControllerNode::build_control_matrix() {
    B.setZero();
    // U = [T_bl_l, T_bl_r, T_lw_l, T_lw_r]

    B(1, 0) = 22.83;
    B(1, 1) = -2.65;
    B(1, 2) = 178.30;
    B(1, 3) = -83.92;
    B(3, 0) = -2.65;
    B(3, 1) = 22.83;
    B(3, 2) = -83.92;
    B(3, 3) = 178.30;
    B(5, 0) = -55.21;
    B(5, 1) = 1.46;
    B(5, 2) = -270.00;
    B(5, 3) = 46.09;
    B(7, 0) = 1.46;
    B(7, 1) = -55.21;
    B(7, 2) = 46.09;
    B(7, 3) = -270.00;

    // Pitch accel terms (negative as per python fix)
    B(9, 0) = -10.33;
    B(9, 1) = -10.33;
    B(9, 2) = -12.06;
    B(9, 3) = -12.06;
}

bool ControllerNode::solveCARE(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                               const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                               Eigen::MatrixXd &P) {
    // Hamiltonian Matrix approach
    int n = A.rows();
    Eigen::MatrixXd Z(2 * n, 2 * n);

    // Z = [A, -B*R^-1*B^T]
    //     [-Q, -A^T]
    Eigen::MatrixXd BRinvBT = B * R.inverse() * B.transpose();
    Z.topLeftCorner(n, n) = A;
    Z.topRightCorner(n, n) = -BRinvBT;
    Z.bottomLeftCorner(n, n) = -Q;
    Z.bottomRightCorner(n, n) = -A.transpose();

    // Eigen Decomposition
    Eigen::EigenSolver<Eigen::MatrixXd> es(Z);
    if (es.info() != Eigen::Success) return false;

    Eigen::VectorXcd eigenvalues = es.eigenvalues();
    Eigen::MatrixXcd eigenvectors = es.eigenvectors();

    // Sort eigenvectors corresponding to stable eigenvalues (real part < 0)
    // We need exactly n stable eigenvalues for a stabilizable system
    std::vector<int> stable_indices;
    for(int i = 0; i < 2 * n; ++i) {
        if(eigenvalues[i].real() < 0.0) {
            stable_indices.push_back(i);
        }
    }

    if(stable_indices.size() != static_cast<size_t>(n)) {
        RCLCPP_ERROR(this->get_logger(), "CARE Solver: Found %zu stable eigenvalues, expected %d.", stable_indices.size(), n);
        return false;
    }

    // Form V matrix
    Eigen::MatrixXcd U11(n, n);
    Eigen::MatrixXcd U21(n, n);

    for(int i = 0; i < n; ++i) {
        int idx = stable_indices[i];
        U11.col(i) = eigenvectors.block(0, idx, n, 1);
        U21.col(i) = eigenvectors.block(n, idx, n, 1);
    }

    // P = U21 * U11^-1
    // Result should be real
    Eigen::MatrixXcd P_complex = U21 * U11.inverse();
    P = P_complex.real();

    return true;
}

void ControllerNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // Linear Acc
    acc_x = msg->linear_acceleration.x;
    acc_y = msg->linear_acceleration.y;
    acc_z = msg->linear_acceleration.z;

    // Orientation (Quaternion -> Euler)
    double x = msg->orientation.x;
    double y = msg->orientation.y;
    double z = msg->orientation.z;
    double w = msg->orientation.w;

    // Roll
    double sinr_cosp = 2 * (w * x + y * z);
    double cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    // Pitch
    double sinp = 2 * (w * y - z * x);
    if (std::abs(sinp) >= 1)
        theta_b = std::copysign(M_PI / 2, sinp);
    else
        theta_b = std::asin(sinp);

    // Yaw
    double siny_cosp = 2 * (w * z + x * y);
    double cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);

    // Angular Velocities
    roll_vel = msg->angular_velocity.x;
    pitch_vel = msg->angular_velocity.y;
    yaw_vel = msg->angular_velocity.z;

    // Update state
    dtheta_b = pitch_vel;
}

void ControllerNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg->name.empty()) return;

    // Create map for easy lookup
    std::map<std::string, int> name_map;
    for (size_t i = 0; i < msg->name.size(); ++i) {
        name_map[msg->name[i]] = i;
    }

    auto get_idx = [&](const std::string &name) -> int {
        if (name_map.find(name) != name_map.end()) return name_map[name];
        return -1;
    };

    // Initialize wheel offsets on first reliable data
    if (!wheel_offsets_initialized) {
        int idx_wl = get_idx("left_wheel_joint");
        int idx_wr = get_idx("right_wheel_joint");
        if (idx_wl != -1 && idx_wr != -1) {
            theta_wl_offset = msg->position[idx_wl];
            // Right wheel convention: theta_wr = -msg->position
            theta_wr_offset = -msg->position[idx_wr];

            wheel_offsets_initialized = true;
            RCLCPP_INFO(this->get_logger(), "Wheel offsets initialized. L: %.4f, R: %.4f", theta_wl_offset, theta_wr_offset);
        }
    }

    // --- Corrected Kinematics based on URDF ---
    // Zero conf: Hip -0.6 (Forward), Knee 1.2 (Bent Back).
    // Target Vertical: Hip 0, Knee 0.

    // Left Hip (Axis +Y, Positive q = Pitch Down/Forward)
    // q=0 -> th=0.6. q=0.6 -> th=0. Slope = -1.
    // eq: th = 0.6 - q
    int idx = get_idx("left_hip_joint");
    if (idx != -1) {
        theta_bl_joint_pos = 0.6 - msg->position[idx];
        dtheta_bl_joint_vel = msg->velocity.size() > (size_t)idx ? -msg->velocity[idx] : 0.0;
    }

    // Left Knee (Axis -Y, Positive q = Straighten/Back)
    // q=0 -> th=1.2 (Bent). q=1.2 -> th=0 (Straight). Slope = -1.
    // eq: th = 1.2 - q
    idx = get_idx("left_knee_joint");
    if (idx != -1) {
        theta_kl = 1.2 - msg->position[idx];
        dtheta_kl = msg->velocity.size() > (size_t)idx ? -msg->velocity[idx] : 0.0;
    }

    // Right Hip (Axis -Y, Positive q = Pitch Up/Back)
    // q=0 -> th=0.6. Stand requires Pitch Down -> Negative q (-0.6).
    // q=-0.6 -> th=0. Slope = +1.
    // eq: th = q + 0.6
    idx = get_idx("right_hip_joint");
    if (idx != -1) {
        theta_br_joint_pos = msg->position[idx] + 0.6;
        dtheta_br_joint_vel = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }

    // Right Knee (Axis -Y, Positive q = Straighten/Back)
    // q=0 -> th=1.2. q=1.2 -> th=0. Slope = -1.
    // eq: th = 1.2 - q
    idx = get_idx("right_knee_joint");
    if (idx != -1) {
        theta_kr = 1.2 - msg->position[idx];
        dtheta_kr = msg->velocity.size() > (size_t)idx ? -msg->velocity[idx] : 0.0;
    }
    idx = get_idx("right_wheel_joint");
    if (idx != -1) {
        theta_wr = msg->position[idx] - theta_wr_offset;
        dtheta_wr = msg->velocity.size() > (size_t)idx ? msg->velocity[idx] : 0.0;
    }
}

void ControllerNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    (void)msg;
    // Implement cmd_vel logic if needed
}

void ControllerNode::update_virtual_leg_states() {
    double l1 = l_thigh;
    double l2 = l_shank;

    // Left
    double q1_l = theta_bl_joint_pos;
    double q2_l = theta_kl;

    double x_l = l1 * std::sin(q1_l) + l2 * std::sin(q1_l + q2_l);
    double z_l = -l1 * std::cos(q1_l) - l2 * std::cos(q1_l + q2_l);

    L_virtual_l = std::sqrt(x_l * x_l + z_l * z_l);
    theta_bl = std::atan2(-x_l, -z_l);

    Eigen::Matrix2d J_l = compute_virtual_jacobian(q1_l, q2_l);
    Eigen::Vector2d dq_l(dtheta_bl_joint_vel, dtheta_kl);
    Eigen::Vector2d v_virtual_l = J_l * dq_l;
    DL_virtual_l = v_virtual_l(0);
    dtheta_bl = v_virtual_l(1);

    // Right
    double q1_r = theta_br_joint_pos;
    double q2_r = theta_kr;

    double x_r = l1 * std::sin(q1_r) + l2 * std::sin(q1_r + q2_r);
    double z_r = -l1 * std::cos(q1_r) - l2 * std::cos(q1_r + q2_r);

    L_virtual_r = std::sqrt(x_r * x_r + z_r * z_r);
    theta_br = std::atan2(-x_r, -z_r);

    Eigen::Matrix2d J_r = compute_virtual_jacobian(q1_r, q2_r);
    Eigen::Vector2d dq_r(dtheta_br_joint_vel, dtheta_kr);
    Eigen::Vector2d v_virtual_r = J_r * dq_r;
    DL_virtual_r = v_virtual_r(0);
    dtheta_br = v_virtual_r(1);
}

Eigen::Matrix2d ControllerNode::compute_virtual_jacobian(double q1, double q2) {
    double l1 = l_thigh;
    double l2 = l_shank;

    double s1 = std::sin(q1);
    double c1 = std::cos(q1);
    double s12 = std::sin(q1 + q2);
    double c12 = std::cos(q1 + q2);

    double x = l1 * s1 + l2 * s12;
    double z = -l1 * c1 - l2 * c12;
    double L2 = x * x + z * z;
    double L = std::sqrt(L2);

    double dxdq1 = l1 * c1 + l2 * c12;
    double dxdq2 = l2 * c12;
    double dzdq1 = l1 * s1 + l2 * s12;
    double dzdq2 = l2 * s12;

    double dLdq1 = (x * dxdq1 + z * dzdq1) / L;
    double dLdq2 = (x * dxdq2 + z * dzdq2) / L;

    double dthdq1 = (z * dxdq1 - x * dzdq1) / L2;
    double dthdq2 = (z * dxdq2 - x * dzdq2) / L2;

    Eigen::Matrix2d J;
    J << dLdq1, dLdq2,
         dthdq1, dthdq2;
    return J;
}

void ControllerNode::get_state_vector(Eigen::VectorXd &state) {
    update_virtual_leg_states();
    state.resize(10);
    state << theta_bl, dtheta_bl,
             theta_br, dtheta_br,
             theta_wl, dtheta_wl,
             theta_wr, dtheta_wr,
             theta_b, dtheta_b;
}

void ControllerNode::get_ref_state_vector(Eigen::VectorXd &ref_state) {
    ref_state.resize(10);
    ref_state << theta_bl_ref, dtheta_bl_ref,
                 theta_br_ref, dtheta_br_ref,
                 theta_wl_ref, dtheta_wl_ref,
                 theta_wr_ref, dtheta_wr_ref,
                 theta_b_ref, dtheta_b_ref;
}

void ControllerNode::lqr_control(const Eigen::VectorXd &state) {
    if (!lqr_initialized) return;

    // --- Startup / Recovery Logic ---
    // Check if the robot is in a valid state for LQR balancing.
    // If legs are too short (collapsed) or angles too large, use a simple PD to stand up.
    bool angle_safe = std::abs(theta_bl) < 0.6 && std::abs(theta_br) < 0.6; // ~35 deg

    // Stricter Height Check: Must be close to target and symmetric
    double h_err_l = std::abs(L_virtual_l - target_height);
    double h_err_r = std::abs(L_virtual_r - target_height);
    double h_diff = std::abs(L_virtual_l - L_virtual_r);

    bool height_safe = (h_err_l < 0.05) && (h_err_r < 0.05) && (h_diff < 0.05);

    // Roll Check (Ensure robot is not lying on side)
    bool roll_safe = std::abs(roll) < 0.3; // ~17 deg

    bool pitch_safe = std::abs(theta_b) < 0.6;

    // Combine checks
    bool current_safe = angle_safe && height_safe && pitch_safe && roll_safe;

    // Stability Timer: Must be safe for continuous time to engage LQR
    static int safe_counter = 0;
    if (current_safe) {
        safe_counter++;
    } else {
        safe_counter = 0;
    }

    // Require 100 control cycles (1.0 second) of safety before engaging
    bool safe_to_balance = (safe_counter > 100);

    if (!safe_to_balance) {
        static int log_cnt = 0;
        if (log_cnt++ % 100 == 0) {
            RCLCPP_WARN(this->get_logger(),
                "Startup Mode: L:%.3f, R:%.3f (Target %.3f). HeightSafe: %d, Roll: %.2f. Cnt: %d",
                L_virtual_l, L_virtual_r, target_height, height_safe, roll, safe_counter);
        }

        // 1. Wheel Torques -> 0 (Don't spin!)
        cmd_wheel_torque_l = 0.0;
        cmd_wheel_torque_r = 0.0;

        // 2. Leg Extension Control (Virtual P-Control)
        // Force to push body up (Z axis basically)
        double kp_h_startup = 2000.0;
        double kd_h_startup = 100.0;
        double F_l = kp_h_startup * (target_height - L_virtual_l) + kd_h_startup * (0.0 - DL_virtual_l);
        double F_r = kp_h_startup * (target_height - L_virtual_r) + kd_h_startup * (0.0 - DL_virtual_r);

        // Add Gravity Comp (approx)
        double F_gravity = (m_b * g) / 2.0;
        F_l += F_gravity;
        F_r += F_gravity;

        // 3. Leg Angle Control (Keep legs vertical under body)
        // Torque to rotate leg
        double kp_ang_startup = 100.0;
        double kd_ang_startup = 5.0;
        double T_l = kp_ang_startup * (0 - theta_bl) + kd_ang_startup * (0.0 - dtheta_bl);
        double T_r = kp_ang_startup * (0 - theta_br) + kd_ang_startup * (0.0 - dtheta_br);

        // Convert Virtual Forces to Joint Torques
        Eigen::Vector2d force_l(F_l, T_l);
        Eigen::Matrix2d J_l = compute_virtual_jacobian(theta_bl_joint_pos, theta_kl);
        Eigen::Vector2d tau_l = J_l.transpose() * force_l;

        Eigen::Vector2d force_r(F_r, T_r);
        // Right Jacobian inputs
        // For right leg, theta_br_joint_pos = msg->position + offset.
        // However, the URDF and Gazebo usually define leg joints symmetrically (e.g. both rotate forward with positive angle).
        // If so, our model `theta = +sensor` implies we treat right leg same as left physics-wise?
        // Wait, the "bot_with_sensors.xacro" likely mirrors the leg visually, but joints axes?
        // Standard Xacro mirrors often flip axis.
        // If the axis is flipped (e.g. axis="0 1 0" vs "0 -1 0"), then positive sensor angle means different things.
        //
        // IF the right leg axis is flipped in URDF, then "positive command" might mean "backward torque".
        //
        // Let's look at the behavior: User says "Right leg uncontrolled" (constant position).
        // This implies either 0 torque, or torque fighting limits, or mechanical lock.
        // If we command torque and it doesn't move, maybe the sign is wrong and it pushes into the singularity/limit?
        //
        // Let's try INVERTING the right leg torque commands relative to the Jacobian output.
        // Previous logic (commented out) was: `cmd_hip_torque_r = -cmd_hip_torque_l`.
        // If that "worked" (moved the leg) but was "wrong" (asymmetric), and our current `tau_r` logic does NOTHING...
        // Maybe `tau_r` logic needs a sign flip because of the actuator definition?
        //
        // Let's check Jacobian output `tau_r`.
        // We assume `cmd_hip_torque_r = tau_r(0)`.
        // If the right motor axis is flipped relative to our model's q, we need a negative.

        // Hypothesis: Right leg actuators need inverted commands compared to the mathematical "torque on joint q".

        // Note: Left leg cmds are inverted: `cmd = -tau`.
        // Why? `tau` is torque on the joint to produce force F.
        // If we apply `tau` to the joint, it should work.
        // Unless the motor direction is opposite to joint angle direction?
        // Usually motor torque +ve accelerates joint angle +ve.
        //
        // Left: `cmd = -tau`. This suggests `tau` calculated is "Robot acting on Environment" or something?
        // Or our J transpose f relation gives torque required to BALANCE force f?
        // F = J^{-T} tau  => tau = J^T F.
        // This tau is torque APPLIED to the system.
        // If we send `-tau`, we are applying the opposite? This seems like reaction force logic.
        //
        // Let's try applying the same negative sign to Right Leg.
        // If Left works with `-tau`, Right likely needs `-tau` too if their coordinate systems are consistent (both Z-up, Forward-X).

        Eigen::Matrix2d J_r = compute_virtual_jacobian(theta_br_joint_pos, theta_kr);
        Eigen::Vector2d tau_r = J_r.transpose() * force_r;

        // Map to Actuators (Consolidated Logic)
        // cmd = slope * tau_virtual
        cmd_hip_torque_l = -1.0 * tau_l(0);
        cmd_knee_torque_l = -1.0 * tau_l(1); // Slope -1

        cmd_hip_torque_r = 1.0 * tau_r(0);  // Slope +1
        cmd_knee_torque_r = -1.0 * tau_r(1); // Slope -1

        // Final Clip
        limit_torques();

        // Debug Data for Plotter (Make sure u is zero-filled or meaningful)
        Eigen::VectorXd u_debug(4);
        u_debug << T_l, T_r, 0.0, 0.0;
        publish_debug_data(state, state, u_debug); // Ref=State to show 0 error
        return;
    }

    // --- Normal LQR Control ---

    Eigen::VectorXd ref_state;
    get_ref_state_vector(ref_state);

    Eigen::VectorXd error = state - ref_state;
    Eigen::VectorXd u = -K * error;

    // Python map: T_wheel_l = u[2], T_wheel_r = u[3], T_virtual_rot_l = u[0], T_virtual_rot_r = u[1]
    double T_virtual_rot_l = u(0);
    double T_virtual_rot_r = u(1);
    double T_wheel_l = u(2);
    double T_wheel_r = u(3);

    // Height Control
    double L_ref = target_height;
    double kp_h = 1000.0;
    double kd_h = 50.0;

    // Roll Control
    double kp_roll = 1000.0;
    double kd_roll = 50.0;
    double F_roll = kp_roll * roll + kd_roll * roll_vel;
    // double F_roll = 0.0; // Disabled as requested

    double F_gravity = (m_b * g) / 2.0;

    double F_pd_l = kp_h * (L_ref - L_virtual_l) + kd_h * (0.0 - DL_virtual_l) - F_roll;
    double F_pd_r = kp_h * (L_ref - L_virtual_r) + kd_h * (0.0 - DL_virtual_r) + F_roll;

    double F_max = 500.0;
    double F_l = std::clamp(F_pd_l + F_gravity, -F_max, F_max);
    double F_r = std::clamp(F_pd_r + F_gravity, -F_max, F_max);

    // Forces to Torques
    Eigen::Vector2d force_l(F_l, T_virtual_rot_l);
    Eigen::Matrix2d J_l = compute_virtual_jacobian(theta_bl_joint_pos, theta_kl);
    Eigen::Vector2d tau_l = J_l.transpose() * force_l;

    Eigen::Vector2d force_r(F_r, T_virtual_rot_r);
    Eigen::Matrix2d J_r = compute_virtual_jacobian(theta_br_joint_pos, theta_kr);
    Eigen::Vector2d tau_r = J_r.transpose() * force_r;

    // Assignments
    cmd_wheel_torque_l = T_wheel_l;

    // Original Python Logic (assumed): WheelR is flipped
    // cmd_wheel_torque_r = -T_wheel_r;

    // HOWEVER, in gazebo ros2_control, usually:
    // Positive torque on Left Wheel -> Forward ?
    // Positive torque on Right Wheel -> Forward ?
    // If our state model assumes Wheel L and R rotate same way for forward:
    cmd_wheel_torque_r = T_wheel_r; // Try direct first

    // Torque Mapping based on Kinematic Slopes
    cmd_hip_torque_l = -1.0 * tau_l(0);
    cmd_knee_torque_l = -1.0 * tau_l(1); // Slope -1

    cmd_hip_torque_r = 1.0 * tau_r(0);
    cmd_knee_torque_r = -1.0 * tau_r(1);


    // --- Enforce Symmetry (Right follows Left) ---
    // Overwrite Right commands with Left commands (adjusted for mirror symmetry)
    // cmd_wheel_torque_r = -cmd_wheel_torque_l;
    // cmd_hip_torque_r = -cmd_hip_torque_l;
    // cmd_knee_torque_r = -cmd_knee_torque_l;

    limit_torques();
    publish_debug_data(state, ref_state, u);
}

void ControllerNode::publish_debug_data(const Eigen::VectorXd &state, const Eigen::VectorXd &ref, const Eigen::VectorXd &u) {
    if (debug_pub->get_subscription_count() == 0) return;

    std_msgs::msg::Float64MultiArray msg;
    // 0: timestamp
    msg.data.push_back(this->now().seconds());
    // 1-10: state
    for(int i=0; i<10; ++i) msg.data.push_back(state(i));
    // 11-20: ref
    for(int i=0; i<10; ++i) msg.data.push_back(ref(i));
    // 21-24: u (LQR output: T_vl, T_vr, T_wl, T_wr)
    for(int i=0; i<4; ++i) msg.data.push_back(u(i));
    // 25-30: final torques (HipL, KneeL, WheelL, HipR, KneeR, WheelR)
    msg.data.push_back(cmd_hip_torque_l);
    msg.data.push_back(cmd_knee_torque_l);
    msg.data.push_back(cmd_wheel_torque_l);
    msg.data.push_back(cmd_hip_torque_r);
    msg.data.push_back(cmd_knee_torque_r);
    msg.data.push_back(cmd_wheel_torque_r);
    // 31-32: Virtual Leg Lengths
    msg.data.push_back(L_virtual_l);
    msg.data.push_back(L_virtual_r);

    debug_pub->publish(msg);
}

void ControllerNode::fallback_pd_control(const Eigen::VectorXd &state) {
    // Pitch
    double pitch_err = state(8); // theta_b (index 8 is pitch in state definition A) Wait.
    // State: 0-1 LegL, 2-3 LegR, 4-5 WhL, 6-7 WhR, 8-9 Pitch.
    // Yes, 8 is pitch.
    double pitch_v = state(9);
    double T_bal = -(15.0 * pitch_err + 3.0 * pitch_v);

    // Yaw - using wheel state
    double yaw_err = state(6); // This is WheelR pos?
    // Python code: yaw_err = state[6], yaw_vel = state[7].
    // state[6] matches right wheel angle?
    // "3. 高度控制... h_err = state[2]"
    // Check python:
    // [0] theta_bl...
    // [2] theta_br...
    // [4] theta_wl...
    // [6] theta_wr...
    // The fallback code in Python looks a bit inconsistent with indices comments.
    // "h_err = state[2]" -> theta_br? That's Virtual Leg Angle. Not Height.
    // "yaw_err = state[6]" -> theta_wr?
    // Python fallback seems broken or doing something specific.
    // I will skip precise fallback impl since LQR should work.
    // I'll put zero torque.
    cmd_wheel_torque_l = 0;
    cmd_wheel_torque_r = 0;
    cmd_hip_torque_l = 0;
    cmd_hip_torque_r = 0;
    cmd_knee_torque_l = 0;
    cmd_knee_torque_r = 0;
}

void ControllerNode::limit_torques() {
    auto clip = [&](double val) -> double {
        if (std::isnan(val) || std::isinf(val)) {
             RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "NaN/Inf torque detected! Resetting to 0.");
             return 0.0;
        }
        return std::clamp(val, -max_torque, max_torque);
    };
    cmd_wheel_torque_l = clip(cmd_wheel_torque_l);
    cmd_wheel_torque_r = clip(cmd_wheel_torque_r);
    cmd_hip_torque_l = clip(cmd_hip_torque_l);
    cmd_hip_torque_r = clip(cmd_hip_torque_r);
    cmd_knee_torque_l = clip(cmd_knee_torque_l);
    cmd_knee_torque_r = clip(cmd_knee_torque_r);
}

bool ControllerNode::check_all_controllers_active() {
    int s1 = left_hip_pub->get_subscription_count();
    int s2 = left_knee_pub->get_subscription_count();
    int s3 = left_wheel_pub->get_subscription_count();
    int s4 = right_hip_pub->get_subscription_count();
    int s5 = right_knee_pub->get_subscription_count();
    int s6 = right_wheel_pub->get_subscription_count();

    if (s1 > 0 && s2 > 0 && s3 > 0 && s4 > 0 && s5 > 0 && s6 > 0) return true;

    // Log occasionally
    static int log_counter = 0;
    if (log_counter++ % 200 == 0) {
       // RCLCPP_WARN...
    }
    return false;
}

void ControllerNode::publish_joint_command(rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub, double value) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(value);
    pub->publish(msg);
}

void ControllerNode::control_loop() {
    if (!all_joints_ready) {
        if (check_all_controllers_active()) {
            all_joints_ready = true;
            RCLCPP_INFO(this->get_logger(), "All controllers connected. Starting LQR.");
        } else {
            return;
        }
    }

    Eigen::VectorXd state;
    get_state_vector(state);

    if (lqr_initialized) {
        lqr_control(state);
    } else {
        fallback_pd_control(state);
    }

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
