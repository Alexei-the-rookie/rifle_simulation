//
// Created by nuaawzh on 2026/2/11.
//

#include "controller_node.h"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>

using namespace std::chrono_literals;

namespace {
constexpr double kPi = 3.14159265358979323846;

double clip_value(double v, double lo, double hi) {
    if (!std::isfinite(v)) {
        return 0.0;
    }
    return std::clamp(v, lo, hi);
}

double approach(double current, double target, double max_delta) {
    const double delta = target - current;
    if (std::abs(delta) <= max_delta) {
        return target;
    }
    return current + std::copysign(max_delta, delta);
}
}  // namespace

ControllerNode::ControllerNode() : Node("controller_node") {
    // 初始折叠姿态（与 URDF xacro 中的初始关节角一致）
    const double c = (target_height * target_height - l_thigh * l_thigh - l_shank * l_shank) /
                     (2.0 * l_thigh * l_shank);
    initial_knee_angle = std::acos(std::clamp(c, -1.0, 1.0));
    initial_hip_angle = -std::atan2(l_shank * std::sin(initial_knee_angle),
                                    l_thigh + l_shank * std::cos(initial_knee_angle));

    theta_bl_joint_pos = initial_hip_angle;
    theta_br_joint_pos = initial_hip_angle;
    theta_kl = initial_knee_angle;
    theta_kr = initial_knee_angle;
    L_ref = target_height;

    // 初始化 LQR
    init_lqr();

    // 创建发布器
    left_hip_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/left_hip_joint_controller/commands", 10);
    left_knee_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/left_knee_joint_controller/commands", 10);
    left_wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/left_wheel_joint_controller/commands", 10);
    right_hip_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/right_hip_joint_controller/commands", 10);
    right_knee_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/right_knee_joint_controller/commands", 10);
    right_wheel_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/right_wheel_joint_controller/commands", 10);
    odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    debug_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/rifle/debug_state", 10);

    // 创建订阅器
    imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", 10, std::bind(&ControllerNode::imu_callback, this, std::placeholders::_1));
    joint_state_sub = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        std::bind(&ControllerNode::joint_state_callback, this, std::placeholders::_1));
    cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&ControllerNode::cmd_vel_callback, this, std::placeholders::_1));

    // 100 Hz 控制定时器（使用节点时钟）
    control_timer = rclcpp::create_timer(
        this, this->get_clock(), rclcpp::Duration::from_seconds(0.01),
        [this]() { this->control_loop(); });

    RCLCPP_INFO(this->get_logger(),
                "纯LQR轮腿机器人控制器已启动 - 等待所有关节控制器上线...");
}

// ============================================================================
// 模型与 LQR
// ============================================================================

ControllerNode::LegAngles ControllerNode::virtual_leg_joint_angles(double L,
                                                                    double theta) const {
    LegAngles out;
    const double c = (L * L - l_thigh * l_thigh - l_shank * l_shank) /
                     (2.0 * l_thigh * l_shank);
    out.q2 = std::acos(clip_value(c, -1.0, 1.0));
    const double alpha = std::atan2(l_shank * std::sin(out.q2),
                                    l_thigh + l_shank * std::cos(out.q2));
    out.q1 = theta - alpha;
    out.beta = out.q2 - alpha;
    return out;
}

ControllerNode::Bodies ControllerNode::bodies_state(const Eigen::Vector4d &q) const {
    const double L = q(0);
    const double th = q(1);
    const double thw = q(2);
    const double ph = q(3);

    const LegAngles ang = virtual_leg_joint_angles(L, th);
    const double chi = ph + th + ang.beta + thw;
    const double x_w = R_w * chi;
    const double z_w = R_w;
    const double x_h = x_w + L * std::sin(ph + th);
    const double z_h = R_w + L * std::cos(ph + th);
    const double x_b = x_h + body_com_height * std::sin(ph);
    const double z_b = z_h + body_com_height * std::cos(ph);

    const double a_t = ph + ang.q1;
    const double x_t = x_h - l_thigh_com * std::sin(a_t);
    const double z_t = z_h - l_thigh_com * std::cos(a_t);
    const double x_k = x_h - l_thigh * std::sin(a_t);
    const double z_k = z_h - l_thigh * std::cos(a_t);

    const double a_s = ph + ang.q1 + ang.q2;
    const double x_s = x_k - l_shank_com * std::sin(a_s);
    const double z_s = z_k - l_shank_com * std::cos(a_s);

    return {BodyState{x_b, z_b, ph},
            BodyState{x_t, z_t, a_t},
            BodyState{x_s, z_s, a_s},
            BodyState{x_w, z_w, chi}};
}

double ControllerNode::potential(const Eigen::Vector4d &q) const {
    const Bodies b = bodies_state(q);
    return g * (m_b * b[0].z + 2.0 * m_thigh * b[1].z +
                2.0 * m_shank * b[2].z + 2.0 * m_w * b[3].z);
}

Eigen::Vector4d ControllerNode::gravity_vector(const Eigen::Vector4d &q) const {
    constexpr double eps = 1e-6;
    Eigen::Vector4d G = Eigen::Vector4d::Zero();
    for (int i = 0; i < 4; ++i) {
        Eigen::Vector4d dq = Eigen::Vector4d::Zero();
        dq(i) = eps;
        G(i) = (potential(q + dq) - potential(q - dq)) / (2.0 * eps);
    }
    return G;
}

double ControllerNode::find_theta_ref() const {
    auto g_phi = [this](double theta) {
        return gravity_vector(Eigen::Vector4d(L_ref, theta, 0.0, 0.0))(3);
    };

    double lo = -0.6;
    double hi = 0.2;
    double flo = g_phi(lo);
    const double fhi = g_phi(hi);
    if (flo * fhi > 0.0) {
        RCLCPP_WARN(this->get_logger(), "未找到 theta_ref 的根，回退为 0");
        return 0.0;
    }
    for (int i = 0; i < 50; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double fm = g_phi(mid);
        if (flo * fm <= 0.0) {
            hi = mid;
        } else {
            lo = mid;
            flo = fm;
        }
    }
    return 0.5 * (lo + hi);
}

ControllerNode::Vec6 ControllerNode::compute_accel_reference_gains(double w_phi) const {
    const int vel_rows[4] = {1, 3, 5, 7};
    Eigen::Matrix<double, 4, 6> M;
    for (int r = 0; r < 4; ++r) {
        const int row = vel_rows[r];
        M(r, 0) = A(row, 0);  // dL
        M(r, 1) = A(row, 2);  // dtheta
        M(r, 2) = A(row, 6);  // dphi
        M(r, 3) = B(row, 0);  // dF
        M(r, 4) = B(row, 1);  // dTv
        M(r, 5) = B(row, 2);  // dTw
    }

    Eigen::Vector4d target;
    target << 0.0, 0.0, 1.0 / R_w, 0.0;

    Vec6 w_diag;
    w_diag << 1.0, 1.0, w_phi, 1.0, 1.0, 1.0;
    const Mat6 Winv = w_diag.cwiseInverse().asDiagonal();

    const Eigen::MatrixXd Aw = (M * Winv).cast<double>();
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(
        Aw, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Eigen::VectorXd y = svd.solve(target);
    const Vec6 result = Winv * y;
    return result;
}

double ControllerNode::compute_scissor_comp_gain() const {
    const double L = L_ref;
    const double th = theta_ref;
    constexpr double eps = 1e-6;
    const double beta_p = virtual_leg_joint_angles(L + eps, th).beta;
    const double beta_m = virtual_leg_joint_angles(L - eps, th).beta;
    const double dbeta_dL = (beta_p - beta_m) / (2.0 * eps);
    const double H = L * std::cos(th);
    return (-(H / R_w) / (std::cos(th) * std::cos(th)) - 1.0 -
            dbeta_dL * L * std::tan(th));
}

void ControllerNode::build_full_linear_model(const Eigen::Vector4d &q_ref,
                                             Mat8 &A_out, Mat83 &B_out,
                                             Eigen::Vector4d &G_ref) const {
    constexpr double eps = 1e-6;

    auto deriv = [eps](auto fun, const Eigen::Vector4d &q) {
        Eigen::Vector4d out;
        for (int i = 0; i < 4; ++i) {
            Eigen::Vector4d dq = Eigen::Vector4d::Zero();
            dq(i) = eps;
            out(i) = (fun(q + dq) - fun(q - dq)) / (2.0 * eps);
        }
        return out;
    };

    const double mass[4] = {m_b, m_thigh, m_shank, m_w};
    const double inertia[4] = {I_b, I_thigh, I_shank, I_w};
    const int count[4] = {1, 2, 2, 2};

    Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
    for (int idx = 0; idx < 4; ++idx) {
        auto get_x = [this, idx](const Eigen::Vector4d &q) {
            return bodies_state(q)[idx].x;
        };
        auto get_z = [this, idx](const Eigen::Vector4d &q) {
            return bodies_state(q)[idx].z;
        };
        auto get_a = [this, idx](const Eigen::Vector4d &q) {
            return bodies_state(q)[idx].a;
        };
        const Eigen::Vector4d Jx = deriv(get_x, q_ref);
        const Eigen::Vector4d Jz = deriv(get_z, q_ref);
        const Eigen::Vector4d E = deriv(get_a, q_ref);
        M += count[idx] * (mass[idx] * (Jx * Jx.transpose() + Jz * Jz.transpose()) +
                           inertia[idx] * (E * E.transpose()));
    }

    const Eigen::Vector4d G = gravity_vector(q_ref);
    Eigen::Matrix4d Kg = Eigen::Matrix4d::Zero();
    for (int j = 0; j < 4; ++j) {
        Eigen::Vector4d dq = Eigen::Vector4d::Zero();
        dq(j) = eps;
        Kg.col(j) = (gravity_vector(q_ref + dq) - gravity_vector(q_ref - dq)) /
                    (2.0 * eps);
    }

    Eigen::Matrix<double, 4, 3> Bq = Eigen::Matrix<double, 4, 3>::Zero();
    Bq(0, 0) = 2.0;
    Bq(1, 1) = 2.0;
    Bq(2, 2) = 2.0;

    const Eigen::Matrix4d M_inv = M.inverse();
    const Eigen::Matrix4d Aq = -M_inv * Kg;
    const Eigen::Matrix<double, 4, 3> Bq_dyn = M_inv * Bq;

    Mat8 A_local = Mat8::Zero();
    Mat83 B_local = Mat83::Zero();
    const int pos_idx[4] = {0, 2, 4, 6};
    const int vel_idx[4] = {1, 3, 5, 7};
    for (int i = 0; i < 4; ++i) {
        A_local(pos_idx[i], vel_idx[i]) = 1.0;
        for (int j = 0; j < 4; ++j) {
            A_local(vel_idx[i], pos_idx[j]) = Aq(i, j);
        }
        for (int j = 0; j < 3; ++j) {
            B_local(vel_idx[i], j) = Bq_dyn(i, j);
        }
    }

    A_out = A_local;
    B_out = B_local;
    G_ref = G;
}

bool ControllerNode::solveCARE(const Eigen::MatrixXd &A_in,
                               const Eigen::MatrixXd &B_in,
                               const Eigen::MatrixXd &Q_in,
                               const Eigen::MatrixXd &R_in,
                               Eigen::MatrixXd &P_out) const {
    const int n = static_cast<int>(A_in.rows());
    if (B_in.rows() != n || Q_in.rows() != n || Q_in.cols() != n ||
        R_in.rows() != B_in.cols() || R_in.cols() != B_in.cols()) {
        return false;
    }

    const Eigen::MatrixXd R_inv = R_in.inverse();
    const Eigen::MatrixXd BRinvBT = B_in * R_inv * B_in.transpose();

    Eigen::MatrixXd Z(2 * n, 2 * n);
    Z.topLeftCorner(n, n) = A_in;
    Z.topRightCorner(n, n) = -BRinvBT;
    Z.bottomLeftCorner(n, n) = -Q_in;
    Z.bottomRightCorner(n, n) = -A_in.transpose();

    Eigen::EigenSolver<Eigen::MatrixXd> es(Z);
    if (es.info() != Eigen::Success) {
        return false;
    }

    const Eigen::VectorXcd eigenvalues = es.eigenvalues();
    const Eigen::MatrixXcd eigenvectors = es.eigenvectors();

    std::vector<int> stable_indices;
    stable_indices.reserve(n);
    for (int i = 0; i < 2 * n; ++i) {
        if (eigenvalues[i].real() < 0.0) {
            stable_indices.push_back(i);
        }
    }
    if (static_cast<int>(stable_indices.size()) != n) {
        return false;
    }

    Eigen::MatrixXcd U11(n, n);
    Eigen::MatrixXcd U21(n, n);
    for (int i = 0; i < n; ++i) {
        const int idx = stable_indices[i];
        U11.col(i) = eigenvectors.block(0, idx, n, 1);
        U21.col(i) = eigenvectors.block(n, idx, n, 1);
    }

    const Eigen::MatrixXcd U11_inv = U11.inverse();
    if (!U11_inv.allFinite()) {
        return false;
    }
    Eigen::MatrixXcd P_complex = U21 * U11_inv;
    P_out = P_complex.real();
    P_out = 0.5 * (P_out + P_out.transpose());
    return P_out.allFinite();
}

void ControllerNode::init_lqr() {
    theta_ref = find_theta_ref();
    scissor_comp_gain = compute_scissor_comp_gain();

    const Eigen::Vector4d q_ref(L_ref, theta_ref, 0.0, 0.0);
    Eigen::Vector4d G_ref;
    build_full_linear_model(q_ref, A, B, G_ref);

    u_ff << 0.5 * G_ref(0), 0.5 * G_ref(1), 0.0;
    accel_ref_gains = compute_accel_reference_gains();

    Q.setZero();
    Q.diagonal() << 100.0, 10.0, 2.5, 0.25, 0.0, 0.01, 5.0, 0.5;
    R.setZero();
    R.diagonal() << 0.01, 10.0, 1.0;

    // q[4]（轮子绝对位置）权重为 0 时闭环有一个零模态；
    // 求解 CARE 时加极小正则项以得到稳定的 8 维不变子空间，
    // Controller 中 state[4] 恒为 0，所以该列增益不影响控制。
    Mat8 Q_reg = Q;
    Q_reg(4, 4) = 1e-10;

    Eigen::MatrixXd P;
    const Eigen::MatrixXd A_d = A;
    const Eigen::MatrixXd B_d = B;
    const Eigen::MatrixXd Q_d = Q_reg;
    const Eigen::MatrixXd R_d = R;
    if (solveCARE(A_d, B_d, Q_d, R_d, P)) {
        K = (R.inverse() * B.transpose() * P).cast<double>();
        K.col(4).setZero();
        lqr_ok = true;
        RCLCPP_INFO(this->get_logger(), "LQR增益矩阵计算成功");
        RCLCPP_INFO(this->get_logger(),
                    "K矩阵维度: 3x8 | 平衡参考: L_ref=%.3f m, theta_ref=%.4f rad, "
                    "u_ff=[F=%.2f N, Tv=%.2f Nm]",
                    L_ref, theta_ref, u_ff(0), u_ff(1));
        validate_lqr();
    } else {
        lqr_ok = false;
        RCLCPP_ERROR(this->get_logger(), "LQR增益计算失败");
    }
}

void ControllerNode::validate_lqr() const {
    const Eigen::MatrixXd closed_loop = A - B * K;
    Eigen::EigenSolver<Eigen::MatrixXd> es(closed_loop);
    if (es.info() != Eigen::Success) {
        RCLCPP_WARN(this->get_logger(), "无法计算闭环特征值");
        return;
    }
    const auto ev = es.eigenvalues();
    double max_real = -1e9;
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(4);
    for (int i = 0; i < ev.size(); ++i) {
        max_real = std::max(max_real, ev[i].real());
        if (i > 0) {
            ss << ", ";
        }
        ss << ev[i].real();
        if (std::abs(ev[i].imag()) > 1e-6) {
            ss << (ev[i].imag() >= 0 ? "+" : "") << ev[i].imag() << "j";
        }
    }
    RCLCPP_INFO(this->get_logger(), "闭环系统特征值: [%s]", ss.str().c_str());
    if (max_real < -1e-6) {
        RCLCPP_INFO(this->get_logger(), "LQR理论上稳定");
    } else if (max_real <= 1e-6) {
        RCLCPP_INFO(this->get_logger(), "LQR除轮子位置零模态外稳定（纯速度控制）");
    } else {
        RCLCPP_ERROR(this->get_logger(), "LQR理论上不稳定！");
    }
}

// ============================================================================
// ROS 回调
// ============================================================================

void ControllerNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    acc_x = msg->linear_acceleration.x;
    acc_y = msg->linear_acceleration.y;
    acc_z = msg->linear_acceleration.z;

    const double x = msg->orientation.x;
    const double y = msg->orientation.y;
    const double z = msg->orientation.z;
    const double w = msg->orientation.w;
    imu_orientation = {x, y, z, w};
    imu_orientation_valid = true;

    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (w * y - z * x);
    if (std::abs(sinp) >= 1.0) {
        theta_b = std::copysign(kPi / 2.0, sinp);
    } else {
        theta_b = std::asin(sinp);
    }

    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);

    roll_vel = msg->angular_velocity.x;
    pitch_vel = msg->angular_velocity.y;
    yaw_vel = msg->angular_velocity.z;
    dtheta_b = pitch_vel;
}

void ControllerNode::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg->name.empty()) {
        return;
    }
    joint_state_received = true;

    std::map<std::string, int> name_map;
    for (size_t i = 0; i < msg->name.size(); ++i) {
        name_map[msg->name[i]] = static_cast<int>(i);
    }

    auto get_idx = [&](const std::string &name) -> int {
        auto it = name_map.find(name);
        return it == name_map.end() ? -1 : it->second;
    };
    auto has_pos = [&](int idx) {
        return idx >= 0 && msg->position.size() > static_cast<size_t>(idx);
    };
    auto has_vel = [&](int idx) {
        return idx >= 0 && msg->velocity.size() > static_cast<size_t>(idx);
    };
    auto has_eff = [&](int idx) {
        return idx >= 0 && msg->effort.size() > static_cast<size_t>(idx);
    };

    // 左腿
    int idx = get_idx("left_hip_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_bl_joint_pos = msg->position[idx] + initial_hip_angle;
        dtheta_bl_joint_vel = has_vel(idx) ? msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_hip_l = msg->effort[idx];
    }
    idx = get_idx("left_knee_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_kl = msg->position[idx] + initial_knee_angle;
        dtheta_kl = has_vel(idx) ? msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_knee_l = msg->effort[idx];
    }
    idx = get_idx("left_wheel_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_wl = msg->position[idx];
        dtheta_wl = has_vel(idx) ? msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_wheel_l = msg->effort[idx];
    }

    // 右腿（镜像处理）
    idx = get_idx("right_hip_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_br_joint_pos = -msg->position[idx] + initial_hip_angle;
        dtheta_br_joint_vel = has_vel(idx) ? -msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_hip_r = -msg->effort[idx];
    }
    idx = get_idx("right_knee_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_kr = -msg->position[idx] + initial_knee_angle;
        dtheta_kr = has_vel(idx) ? -msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_knee_r = -msg->effort[idx];
    }
    idx = get_idx("right_wheel_joint");
    if (idx != -1) {
        if (has_pos(idx)) theta_wr = -msg->position[idx];
        dtheta_wr = has_vel(idx) ? -msg->velocity[idx] : 0.0;
        if (has_eff(idx)) tau_wheel_r = -msg->effort[idx];
    }
}

void ControllerNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    cmd_linear = clip_value(msg->linear.x, -max_linear_speed, max_linear_speed);
    cmd_yaw_rate = clip_value(msg->angular.z, -max_angular_speed, max_angular_speed);
}

// ============================================================================
// 状态与运动学
// ============================================================================

Eigen::Matrix2d ControllerNode::compute_virtual_jacobian(double q1, double q2) const {
    const double l1 = l_thigh;
    const double l2 = l_shank;

    const double s1 = std::sin(q1);
    const double c1 = std::cos(q1);
    const double s12 = std::sin(q1 + q2);
    const double c12 = std::cos(q1 + q2);

    const double x = -l1 * s1 - l2 * s12;
    const double z = -l1 * c1 - l2 * c12;
    const double L2 = x * x + z * z;
    const double L = std::sqrt(L2);

    const double dxdq1 = -l1 * c1 - l2 * c12;
    const double dxdq2 = -l2 * c12;
    const double dzdq1 = l1 * s1 + l2 * s12;
    const double dzdq2 = l2 * s12;

    const double dLdq1 = (x * dxdq1 + z * dzdq1) / L;
    const double dLdq2 = (x * dxdq2 + z * dzdq2) / L;
    const double dthdq1 = (z * dxdq1 - x * dzdq1) / L2;
    const double dthdq2 = (z * dxdq2 - x * dzdq2) / L2;

    Eigen::Matrix2d J;
    J << dLdq1, dLdq2, dthdq1, dthdq2;
    return J;
}

void ControllerNode::update_virtual_leg_states() {
    auto calc_leg = [this](double q1, double q2, double dq1, double dq2,
                           double &L, double &th, double &DL, double &dth) {
        const double x = -l_thigh * std::sin(q1) - l_shank * std::sin(q1 + q2);
        const double z = -l_thigh * std::cos(q1) - l_shank * std::cos(q1 + q2);
        L = std::sqrt(x * x + z * z);
        th = std::atan2(-x, -z);

        const Eigen::Matrix2d J = compute_virtual_jacobian(q1, q2);
        const Eigen::Vector2d dq(dq1, dq2);
        const Eigen::Vector2d v = J * dq;
        DL = v(0);
        dth = v(1);
    };

    calc_leg(theta_bl_joint_pos, theta_kl, dtheta_bl_joint_vel, dtheta_kl,
             L_virtual_l, theta_bl, DL_virtual_l, dtheta_bl);
    calc_leg(theta_br_joint_pos, theta_kr, dtheta_br_joint_vel, dtheta_kr,
             L_virtual_r, theta_br, DL_virtual_r, dtheta_br);
}

ControllerNode::Vec8 ControllerNode::get_state_vector() {
    update_virtual_leg_states();
    const double L = 0.5 * (L_virtual_l + L_virtual_r);
    const double L_dot = 0.5 * (DL_virtual_l + DL_virtual_r);
    const double theta_leg = 0.5 * (theta_bl + theta_br);
    const double dtheta_leg = 0.5 * (dtheta_bl + dtheta_br);
    const double dtheta_w = 0.5 * (dtheta_wl + dtheta_wr);
    const double a_ff = accel_ff_scale * a_ref;
    const double kL = accel_ref_gains(0);
    const double k_theta = accel_ref_gains(1);
    const double k_phi = accel_ref_gains(2);

    Vec8 state;
    state << L - (L_ref + kL * a_ff),
             L_dot,
             theta_leg - (theta_ref + k_theta * a_ff),
             dtheta_leg,
             0.0,  // 纯速度控制，不反馈轮子绝对位置（Q[4]=0）
             dtheta_w - dtheta_w_ref,
             theta_b - k_phi * a_ff,
             dtheta_b;
    return state;
}

void ControllerNode::update_motion_reference(double dt) {
    const double a_des = clip_value(ref_speed_kp * (cmd_linear - v_ref),
                                    -max_linear_accel, max_linear_accel);
    const double a_delta = clip_value(a_des - a_ref,
                                      -max_linear_jerk * dt,
                                      max_linear_jerk * dt);
    a_ref += a_delta;
    double v_new = v_ref + a_ref * dt;
    if ((cmd_linear - v_ref) * (cmd_linear - v_new) <= 0.0 &&
        std::abs(a_des) < 0.05) {
        v_new = cmd_linear;
        a_ref = 0.0;
    }
    v_ref = clip_value(v_new, -max_linear_speed, max_linear_speed);
    dtheta_w_ref = v_ref / R_w;

    yaw_rate_ref = approach(yaw_rate_ref, cmd_yaw_rate, max_angular_accel * dt);

    const double yaw_err = yaw_rate_ref - yaw_vel;
    if (std::abs(yaw_rate_ref) < 0.02 && std::abs(yaw_vel) < 0.02) {
        yaw_rate_integral *= std::exp(-dt / 0.5);
    } else {
        yaw_rate_integral += yaw_err * dt;
    }
    if (ki_yaw_rate > 0.0) {
        const double int_limit = max_tw_diff / ki_yaw_rate;
        yaw_rate_integral = clip_value(yaw_rate_integral, -int_limit, int_limit);
    } else {
        yaw_rate_integral = 0.0;
    }
}

// ============================================================================
// 控制计算
// ============================================================================

void ControllerNode::lqr_control(const Vec8 &state_error) {
    if (lqr_ok) {
        Vec3 u = u_ff - K * state_error;
        const double a_ff = accel_ff_scale * a_ref;
        u += accel_ref_gains.tail<3>() * a_ff;
        debug_u = u;
        apply_virtual_forces(u(0), u(1), u(2));
    } else {
        fallback_pd_control(state_error);
    }
}

void ControllerNode::apply_virtual_forces(double F, double T_virtual, double T_wheel) {
    // Roll 平衡（左右腿支撑力差）
    const double F_roll = 1000.0 * roll + 50.0 * roll_vel;
    const double F_max = 500.0;
    const double F_l = clip_value(F - F_roll, -F_max, F_max);
    const double F_r = clip_value(F + F_roll, -F_max, F_max);
    debug_F_l = F_l;
    debug_F_r = F_r;

    // 偏航角速度 PI 反馈
    double Tw_diff = kp_yaw_rate * (yaw_rate_ref - yaw_vel) +
                     ki_yaw_rate * yaw_rate_integral;
    Tw_diff = clip_value(Tw_diff, -max_tw_diff, max_tw_diff);
    debug_Tw_diff = Tw_diff;

    // 剪刀模态 PD
    const double theta_diff = 0.5 * (theta_bl - theta_br);
    const double dtheta_diff = 0.5 * (dtheta_bl - dtheta_br);
    const double T_v_diff = -(kp_theta_diff * theta_diff +
                              kd_theta_diff * dtheta_diff) +
                            scissor_comp_gain * Tw_diff;
    const double T_v_l = T_virtual + T_v_diff;
    const double T_v_r = T_virtual - T_v_diff;
    debug_Tv_l = T_v_l;
    debug_Tv_r = T_v_r;

    const Eigen::Matrix2d J_l = compute_virtual_jacobian(theta_bl_joint_pos, theta_kl);
    const Eigen::Vector2d tau_l = J_l.transpose() * Eigen::Vector2d(F_l, T_v_l);
    const Eigen::Matrix2d J_r = compute_virtual_jacobian(theta_br_joint_pos, theta_kr);
    const Eigen::Vector2d tau_r = J_r.transpose() * Eigen::Vector2d(F_r, T_v_r);

    const double T_wheel_l = T_wheel - Tw_diff;
    const double T_wheel_r = T_wheel + Tw_diff;
    cmd_wheel_torque_l = T_wheel_l;
    cmd_wheel_torque_r = -T_wheel_r;

    cmd_hip_torque_l = tau_l(0);
    cmd_knee_torque_l = tau_l(1);
    cmd_hip_torque_r = -tau_r(0);
    cmd_knee_torque_r = -tau_r(1);

    limit_torques();
}

void ControllerNode::fallback_pd_control(const Vec8 &s) {
    const double L_err = s(0);
    const double L_dot = s(1);
    const double th_err = s(2);
    const double dth = s(3);
    const double dth_w = s(5);
    const double phi = s(6);
    const double dphi = s(7);

    const double F = u_ff(0) - 500.0 * L_err - 30.0 * L_dot;
    const double T_virtual = u_ff(1) - 10.0 * th_err - 1.0 * dth;
    const double T_wheel = u_ff(2) - 20.0 * phi - 2.0 * dphi - 0.2 * dth_w;
    apply_virtual_forces(F, T_virtual, T_wheel);
}

void ControllerNode::limit_torques() {
    cmd_wheel_torque_l = clip_value(cmd_wheel_torque_l, -max_wheel_torque, max_wheel_torque);
    cmd_wheel_torque_r = clip_value(cmd_wheel_torque_r, -max_wheel_torque, max_wheel_torque);
    cmd_hip_torque_l = clip_value(cmd_hip_torque_l, -max_hip_torque, max_hip_torque);
    cmd_hip_torque_r = clip_value(cmd_hip_torque_r, -max_hip_torque, max_hip_torque);
    cmd_knee_torque_l = clip_value(cmd_knee_torque_l, -max_knee_torque, max_knee_torque);
    cmd_knee_torque_r = clip_value(cmd_knee_torque_r, -max_knee_torque, max_knee_torque);
}

// ============================================================================
// 里程计与调试
// ============================================================================

double ControllerNode::update_odometry(double dt) {
    const double chi_dot_l = dtheta_b + dtheta_bl_joint_vel + dtheta_kl + dtheta_wl;
    const double chi_dot_r = dtheta_b + dtheta_br_joint_vel + dtheta_kr + dtheta_wr;
    const double v = 0.5 * (chi_dot_l + chi_dot_r) * R_w;
    odom_x += v * std::cos(yaw) * dt;
    odom_y += v * std::sin(yaw) * dt;
    return v;
}

void ControllerNode::publish_odometry(double v) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = this->now();
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = odom_x;
    odom.pose.pose.position.y = odom_y;
    odom.pose.pose.position.z = 0.0;
    if (imu_orientation_valid) {
        odom.pose.pose.orientation.x = imu_orientation[0];
        odom.pose.pose.orientation.y = imu_orientation[1];
        odom.pose.pose.orientation.z = imu_orientation[2];
        odom.pose.pose.orientation.w = imu_orientation[3];
    } else {
        odom.pose.pose.orientation.z = std::sin(0.5 * yaw);
        odom.pose.pose.orientation.w = std::cos(0.5 * yaw);
    }
    odom.twist.twist.linear.x = v;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.angular.z = yaw_vel;
    odom.pose.covariance.fill(0.0);
    odom.twist.covariance.fill(0.0);
    const int idx[6] = {0, 7, 14, 21, 28, 35};
    for (int i : idx) {
        odom.pose.covariance[i] = 0.02;
        odom.twist.covariance[i] = 0.05;
    }
    odom_pub->publish(odom);
}

void ControllerNode::publish_debug_state() {
    if (debug_pub->get_subscription_count() == 0) {
        return;
    }
    const double a_ff = accel_ff_scale * a_ref;
    const double kL = accel_ref_gains(0);
    const double k_theta = accel_ref_gains(1);
    const double k_phi = accel_ref_gains(2);

    std_msgs::msg::Float64MultiArray msg;
    msg.data.reserve(33);
    msg.data.push_back(this->now().seconds());
    // 10 维遥测状态
    msg.data.insert(msg.data.end(), {
        theta_bl, dtheta_bl, theta_br, dtheta_br,
        theta_wl, dtheta_wl, theta_wr, dtheta_wr,
        theta_b, dtheta_b});
    // 10 维参考（plotter 不使用，保持与旧格式一致）
    msg.data.insert(msg.data.end(), {
        L_ref + kL * a_ff, 0.0,
        theta_ref + k_theta * a_ff, 0.0,
        0.0, dtheta_w_ref,
        0.0, 0.0,
        k_phi * a_ff, 0.0});
    // 4 维 LQR/虚拟腿输出
    msg.data.insert(msg.data.end(), {
        debug_Tv_l, debug_Tv_r,
        cmd_wheel_torque_l, cmd_wheel_torque_r});
    // 6 维实际关节命令
    msg.data.insert(msg.data.end(), {
        cmd_hip_torque_l, cmd_knee_torque_l, cmd_wheel_torque_l,
        cmd_hip_torque_r, cmd_knee_torque_r, cmd_wheel_torque_r});
    // 2 维虚拟腿长度
    msg.data.insert(msg.data.end(), {L_virtual_l, L_virtual_r});
    debug_pub->publish(msg);
}

// ============================================================================
// 主控制循环
// ============================================================================

bool ControllerNode::check_all_controllers_active() {
    if (!joint_state_received) {
        return false;
    }
    const size_t subs_lh = left_hip_pub->get_subscription_count();
    const size_t subs_lk = left_knee_pub->get_subscription_count();
    const size_t subs_lw = left_wheel_pub->get_subscription_count();
    const size_t subs_rh = right_hip_pub->get_subscription_count();
    const size_t subs_rk = right_knee_pub->get_subscription_count();
    const size_t subs_rw = right_wheel_pub->get_subscription_count();

    if (subs_lh > 0 && subs_lk > 0 && subs_lw > 0 &&
        subs_rh > 0 && subs_rk > 0 && subs_rw > 0) {
        return true;
    }

    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "等待控制器连接... 连接数: LH%zu LK%zu LW%zu | RH%zu RK%zu RW%zu",
        subs_lh, subs_lk, subs_lw, subs_rh, subs_rk, subs_rw);
    return false;
}

void ControllerNode::publish_joint_command(
    const rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr &pub,
    double value) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.push_back(value);
    pub->publish(msg);
}

void ControllerNode::control_loop() {
    if (!all_joints_ready) {
        if (check_all_controllers_active()) {
            all_joints_ready = true;
            RCLCPP_INFO(this->get_logger(),
                        "所有关节控制器已连接，开始执行 LQR 控制！");
        } else {
            return;
        }
    }

    update_motion_reference(0.01);

    const Vec8 state = get_state_vector();
    lqr_control(state);

    // 里程计 20 Hz
    const double v_odom = update_odometry(0.01);
    ++odom_counter;
    if (odom_counter % 5 == 0) {
        publish_odometry(v_odom);
    }

    publish_joint_command(left_wheel_pub, cmd_wheel_torque_l);
    publish_joint_command(right_wheel_pub, cmd_wheel_torque_r);
    publish_joint_command(left_hip_pub, cmd_hip_torque_l);
    publish_joint_command(right_hip_pub, cmd_hip_torque_r);
    publish_joint_command(left_knee_pub, cmd_knee_torque_l);
    publish_joint_command(right_knee_pub, cmd_knee_torque_r);

    publish_debug_state();

    ++log_counter;
    if (log_counter % 10 == 0) {
        RCLCPP_INFO(
            this->get_logger(),
            "pitch=%.2fdeg rate=%.2f roll=%.2fdeg yaw=%.2fdeg yawrate=%.2f "
            "vref=%.2f aref=%.2f yawref=%.2f Twdiff=%.2f "
            "L=%.3f/%.3f Ld=%.2f/%.2f th=%.3f/%.3f dth=%.2f/%.2f "
            "wpos=%.2f/%.2f wvel=%.2f/%.2f F=%.1f/%.1f "
            "u=[F=%.1f,Tv=%.2f,Tw=%.2f]",
            theta_b * 180.0 / kPi, dtheta_b,
            roll * 180.0 / kPi, yaw * 180.0 / kPi, yaw_vel,
            v_ref, a_ref, yaw_rate_ref, debug_Tw_diff,
            L_virtual_l, L_virtual_r,
            DL_virtual_l, DL_virtual_r,
            theta_bl, theta_br,
            dtheta_bl, dtheta_br,
            theta_wl, theta_wr,
            dtheta_wl, dtheta_wr,
            debug_F_l, debug_F_r,
            debug_u(0), debug_u(1), debug_u(2));
    }
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
