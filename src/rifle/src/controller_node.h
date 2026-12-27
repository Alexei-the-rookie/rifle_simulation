//
// Created by nuaawzh on 2026/2/11.
//

#ifndef RIFLE_WS_CONTROLLER_NODE_H
#define RIFLE_WS_CONTROLLER_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

class ControllerNode : public rclcpp::Node {
public:
    ControllerNode();

private:
    // ===================== Basic Math Types =====================
    using Vec8 = Eigen::Matrix<double, 8, 1>;
    using Vec3 = Eigen::Matrix<double, 3, 1>;
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    using Mat6 = Eigen::Matrix<double, 6, 6>;
    using Mat8 = Eigen::Matrix<double, 8, 8>;
    using Mat83 = Eigen::Matrix<double, 8, 3>;
    using Mat3 = Eigen::Matrix<double, 3, 3>;
    using Mat38 = Eigen::Matrix<double, 3, 8>;

    struct LegAngles {
        double q1 = 0.0;
        double q2 = 0.0;
        double beta = 0.0;
    };

    struct BodyState {
        double x = 0.0;
        double z = 0.0;
        double a = 0.0;
    };

    // Order: body, thigh, shank, wheel
    using Bodies = std::array<BodyState, 4>;

    // ===================== Telemetry / State =====================
    double theta_bl = 0.0;          // Left virtual leg angle
    double dtheta_bl = 0.0;         // Left virtual leg angular velocity
    double theta_br = 0.0;          // Right virtual leg angle
    double dtheta_br = 0.0;         // Right virtual leg angular velocity
    double theta_wl = 0.0;          // Left wheel angle
    double dtheta_wl = 0.0;         // Left wheel angular velocity
    double theta_wr = 0.0;          // Right wheel angle
    double dtheta_wr = 0.0;         // Right wheel angular velocity
    double theta_b = 0.0;           // Body pitch angle
    double dtheta_b = 0.0;          // Body pitch angular velocity

    double roll = 0.0;
    double roll_vel = 0.0;
    double yaw = 0.0;
    double yaw_vel = 0.0;
    double pitch_vel = 0.0;

    // Observed joint torques
    double tau_hip_l = 0.0;
    double tau_hip_r = 0.0;
    double tau_knee_l = 0.0;
    double tau_knee_r = 0.0;
    double tau_wheel_l = 0.0;
    double tau_wheel_r = 0.0;

    // Knee / hip joint states
    double theta_kl = 0.0;
    double dtheta_kl = 0.0;
    double theta_kr = 0.0;
    double dtheta_kr = 0.0;

    double theta_bl_joint_pos = 0.0;
    double dtheta_bl_joint_vel = 0.0;
    double theta_br_joint_pos = 0.0;
    double dtheta_br_joint_vel = 0.0;

    // Virtual leg telemetry
    double L_virtual_l = 0.0;
    double DL_virtual_l = 0.0;
    double L_virtual_r = 0.0;
    double DL_virtual_r = 0.0;

    // IMU acceleration
    double acc_x = 0.0;
    double acc_y = 0.0;
    double acc_z = 0.0;

    std::array<double, 4> imu_orientation{0.0, 0.0, 0.0, 1.0};
    bool imu_orientation_valid = false;

    // ===================== Physical Parameters =====================
    const double m_b = 15.0;
    const double g = 9.81;
    const double R_w = 0.058;
    const double I_b = 0.1125;
    const double I_w = 0.001;
    const double l_thigh = 0.230;
    const double l_shank = 0.287;
    const double m_thigh = 1.02;
    const double m_shank = 1.027;
    const double l_thigh_com = 0.115;
    const double l_shank_com = 0.1435;
    const double I_thigh = 0.009;
    const double I_shank = 0.009;
    const double body_com_height = 0.05;
    const double target_height = 0.176;
    const double half_wheel_track = 0.175;
    const double m_w = 0.982;

    double L_ref = 0.176;
    double theta_ref = 0.0;

    double initial_knee_angle = 0.0;
    double initial_hip_angle = 0.0;

    // ===================== Limits =====================
    const double max_wheel_torque = 15.0;
    const double max_hip_torque = 30.0;
    const double max_knee_torque = 50.0;

    // ===================== Motion Control Parameters =====================
    const double max_linear_speed = 0.80;
    const double max_angular_speed = 2.0;
    const double max_linear_accel = 1.2;
    const double max_angular_accel = 4.0;
    const double max_linear_jerk = 20.0;
    const double ref_speed_kp = 8.0;
    const double accel_ff_scale = 0.6;
    const double kp_yaw_rate = 3.0;
    const double ki_yaw_rate = 4.0;
    const double max_tw_diff = 6.0;
    const double kp_theta_diff = 20.0;
    const double kd_theta_diff = 2.5;

    double yaw_rate_integral = 0.0;
    double cmd_linear = 0.0;
    double cmd_yaw_rate = 0.0;
    double v_ref = 0.0;
    double a_ref = 0.0;
    double yaw_rate_ref = 0.0;
    double dtheta_w_ref = 0.0;

    // ===================== LQR Variables =====================
    Mat8 A{};
    Mat83 B{};
    Mat8 Q{};
    Mat3 R{};
    Mat38 K{};
    Vec3 u_ff{};
    Vec6 accel_ref_gains{};
    bool lqr_ok = false;
    double scissor_comp_gain = 0.0;

    // ===================== Control Commands =====================
    double cmd_wheel_torque_l = 0.0;
    double cmd_wheel_torque_r = 0.0;
    double cmd_hip_torque_l = 0.0;
    double cmd_hip_torque_r = 0.0;
    double cmd_knee_torque_l = 0.0;
    double cmd_knee_torque_r = 0.0;

    // Debug telemetry
    Vec3 debug_u{};
    double debug_F_l = 0.0;
    double debug_F_r = 0.0;
    double debug_Tv_l = 0.0;
    double debug_Tv_r = 0.0;
    double debug_Tw_diff = 0.0;

    // ===================== Odometry =====================
    double odom_x = 0.0;
    double odom_y = 0.0;
    int odom_counter = 0;

    // ===================== ROS Interfaces =====================
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_hip_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_knee_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_wheel_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_hip_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_knee_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_wheel_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;

    rclcpp::TimerBase::SharedPtr control_timer;

    bool joint_state_received = false;
    bool all_joints_ready = false;
    int log_counter = 0;

    // ===================== Model / LQR Methods =====================
    void init_lqr();
    LegAngles virtual_leg_joint_angles(double L, double theta) const;
    Bodies bodies_state(const Eigen::Vector4d &q) const;
    double potential(const Eigen::Vector4d &q) const;
    Eigen::Vector4d gravity_vector(const Eigen::Vector4d &q) const;
    double find_theta_ref() const;
    Vec6 compute_accel_reference_gains(double w_phi = 10.0) const;
    double compute_scissor_comp_gain() const;
    void build_full_linear_model(const Eigen::Vector4d &q_ref,
                                 Mat8 &A_out, Mat83 &B_out,
                                 Eigen::Vector4d &G_ref) const;
    bool solveCARE(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                   const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                   Eigen::MatrixXd &P) const;
    void validate_lqr() const;

    // ===================== ROS Callbacks =====================
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

    // ===================== Control Methods =====================
    void control_loop();
    void update_virtual_leg_states();
    Eigen::Matrix2d compute_virtual_jacobian(double q1, double q2) const;
    Vec8 get_state_vector();
    void update_motion_reference(double dt);
    void lqr_control(const Vec8 &state_error);
    void apply_virtual_forces(double F, double T_virtual, double T_wheel);
    void fallback_pd_control(const Vec8 &state_error);
    void limit_torques();
    void publish_joint_command(const rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr &pub,
                               double value);
    bool check_all_controllers_active();

    // ===================== Odometry / Debug =====================
    double update_odometry(double dt);
    void publish_odometry(double v);
    void publish_debug_state();
};

#endif // RIFLE_WS_CONTROLLER_NODE_H
