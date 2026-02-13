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
#include <Eigen/Dense>
#include <cmath>
#include <map>
#include <string>
#include <vector>

class ControllerNode : public rclcpp::Node {
public:
    ControllerNode();

private:
    // --- State Variables (10-dim State Vector) ---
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

    double roll = 0.0;              // Body roll angle
    double roll_vel = 0.0;
    double yaw = 0.0;
    double yaw_vel = 0.0;
    double pitch_vel = 0.0;

    // --- Joint State ---
    double theta_kl = 0.0;
    double dtheta_kl = 0.0;
    double theta_kr = 0.0;
    double dtheta_kr = 0.0;

    double theta_bl_joint_pos = 0.0; // Left hip joint position
    double dtheta_bl_joint_vel = 0.0;
    double theta_br_joint_pos = 0.0; // Right hip joint position (mirrored)
    double dtheta_br_joint_vel = 0.0;

    bool wheel_offsets_initialized = false;
    double theta_wl_offset = 0.0;
    double theta_wr_offset = 0.0;

    // --- Virtual Leg State ---
    double L_virtual_l = 0.0;
    double DL_virtual_l = 0.0;
    double L_virtual_r = 0.0;
    double DL_virtual_r = 0.0;

    // --- Sensors ---
    double acc_x = 0.0;
    double acc_y = 0.0;
    double acc_z = 0.0;

    // --- Reference State ---
    double theta_bl_ref = 0.0;
    double dtheta_bl_ref = 0.0;
    double theta_br_ref = 0.0;
    double dtheta_br_ref = 0.0;
    double theta_wl_ref = 0.0;
    double dtheta_wl_ref = 0.0;
    double theta_wr_ref = 0.0;
    double dtheta_wr_ref = 0.0;
    double theta_b_ref = 0.0;
    double dtheta_b_ref = 0.0;

    // --- LQR Matrices ---
    Eigen::Matrix<double, 10, 10> A;
    Eigen::Matrix<double, 10, 4> B;
    Eigen::Matrix<double, 10, 10> Q;
    Eigen::Matrix<double, 4, 4> R;
    Eigen::Matrix<double, 4, 10> K;

    bool lqr_initialized = false;

    // --- Physical Parameters ---
    const double m_b = 15.0;
    const double g = 9.81;
    const double R_w = 0.058;
    const double l_thigh = 0.230;
    const double l_shank = 0.287;
    // Updated target height to match semi-tight spawn (prevent startup collapse)
    const double target_height = 0.176;

    // Offsets to convert URDF squat pose to physical angles (Positive = Forward/Unbent)
    // URDF: Hip -0.6 (Forward 0.6), Knee 1.2 (Backward 1.2)
    // Internal Control assumes: Hip=0 (Vertical), Knee=0 (Straight)
    // So we must add offsets to raw 0 readings.
    const double offset_hip = 0.6;
    const double offset_knee = -1.2;

    // --- Control Commands ---
    double cmd_wheel_torque_l = 0.0;
    double cmd_wheel_torque_r = 0.0;
    double cmd_hip_torque_l = 0.0;
    double cmd_hip_torque_r = 0.0;
    double cmd_knee_torque_l = 0.0;
    double cmd_knee_torque_r = 0.0;

    const double max_torque = 30.0;

    // --- ROS Interfaces ---
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_hip_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_knee_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr left_wheel_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_hip_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_knee_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr right_wheel_pub;

    // Debug publisher
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;

    rclcpp::TimerBase::SharedPtr control_timer;

    bool all_joints_ready = false;

    // --- Methods ---
    void init_lqr();
    void build_system_matrix();
    void build_control_matrix();

    // Helper to solve Continuous Algebraic Riccati Equation
    // Solves A^T P + P A - P B R^-1 B^T P + Q = 0
    bool solveCARE(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                   const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                   Eigen::MatrixXd &P);

    void validate_lqr();

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg);

    void control_loop();
    void update_virtual_leg_states();

    Eigen::Matrix2d compute_virtual_jacobian(double q1, double q2);

    void get_state_vector(Eigen::VectorXd &state);
    void get_ref_state_vector(Eigen::VectorXd &ref_state);

    void lqr_control(const Eigen::VectorXd &state);
    void fallback_pd_control(const Eigen::VectorXd &state);
    void check_safety_and_limit(); // Renamed/Refactored from limit_torques
    void publish_debug_data(const Eigen::VectorXd &state, const Eigen::VectorXd &ref, const Eigen::VectorXd &u);

    void limit_torques();

    bool check_all_controllers_active();
    void publish_joint_command(rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub, double value);
};

#endif //RIFLE_WS_CONTROLLER_NODE_H

