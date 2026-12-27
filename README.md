# Rifle — 双轮腿平衡机器人仿真

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF7A00)](https://gazebosim.org/)
[![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=c%2B%2B&logoColor=white)](https://isocpp.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0)

基于 **ROS 2 Jazzy + Gazebo Sim（Harmonic）** 的双轮腿机器人平衡控制仿真项目。机器人由机体、左右两条两段式腿和两个驱动轮组成；控制器把每条两段腿等效为一条可变长度的虚拟腿，使用 **LQR** 同时完成姿态平衡、虚拟腿长与腿角镇定、速度跟踪和机动辅助，并通过 Gazebo 的 `ros2_control` **effort（力矩）接口**直接驱动六个关节电机。

整个项目使用 **C++17** 实现，不依赖 Python 控制节点。

---

## 目录

- [功能特性](#功能特性)
- [系统架构](#系统架构)
- [环境与依赖](#环境与依赖)
- [快速开始](#快速开始)
- [启动参数](#启动参数)
- [运动控制](#运动控制)
- [控制原理](#控制原理)
- [主要参数](#主要参数)
- [ROS 接口](#ros-接口)
- [数据记录与绘图](#数据记录与绘图)
- [已验证行为](#已验证行为)
- [常见问题](#常见问题)
- [当前限制与后续方向](#当前限制与后续方向)

---

## 功能特性

- **完整的 Gazebo 仿真模型**：机体 + 左右两段式腿 + 双轮 + IMU，URDF/Xacro 参数化建模。
- **全力矩控制**：六个关节均通过 `ros2_control` effort 接口控制，控制器以 100 Hz 运行。
- **安全启动流程**：Gazebo 保持暂停 → 加载并配置控制器 → 激活控制器 → 解除仿真暂停，避免机器人在控制上线前倒下。
- **8 状态 LQR 平衡控制**：统一控制虚拟腿长 `L`、虚拟腿角 `theta_leg`、轮速和机体俯仰角 `phi`。
- **加速度前馈与腿部机动辅助**：利用线性化模型自动求解“每 `1 m/s²` 加速度”对应的腿姿与力矩前馈，使加减速更平稳。
- **偏航与差动控制**：偏航角速度 PI + 左右腿剪刀模态 PD + 差动轮力矩补偿。
- **Roll 稳定**：通过左右腿支撑力差抑制侧倾。
- **速度平滑参考**：对线速度/角速度指令进行加速度与加加速度限制。
- **平面里程计**：发布 `/odom`（20 Hz）。
- **调试与可视化**：发布 `/rifle/debug_state`，由 C++ `plotter_node` 记录数据并用 Cairo 生成 PNG 曲线图。
- **键盘遥控**：可选启动 `teleop_twist_keyboard`。

---

## 系统架构

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Sim (Harmonic)"]
        World["empty.sdf"]
        Robot["轮腿机器人模型<br/>URDF + ros2_control"]
        IMU["IMU 传感器"]
    end

    Bridge["ros_gz_bridge<br/>/imu, /clock"]

    subgraph ROS2["ROS 2 Jazzy"]
        CM["controller_manager<br/>joint_state_broadcaster<br/>6 × forward_command_controller"]
        Act["startup_activator<br/>激活控制器 / 解除暂停"]
        Ctrl["controller_node<br/>C++ LQR 控制器"]
        Plot["plotter_node<br/>数据记录 + Cairo 绘图"]
        Teleop["teleop_twist_keyboard<br/>(可选)"]
        Odom["/odom"]
        Debug["/rifle/debug_state"]
    end

    World --> Robot
    Robot --> IMU
    IMU --> Bridge --> Ctrl
    Robot --> CM
    CM -->|"/joint_states"| Ctrl
    Ctrl -->|"6 关节力矩命令"| CM
    CM -->|"effort"| Robot
    Act -->|"/controller_manager/switch_controller"| CM
    Act -->|"解除暂停"| World
    Teleop -->|"/cmd_vel"| Ctrl
    Ctrl --> Odom
    Ctrl --> Debug --> Plot
```

### 启动时序

`ros2 launch rifle rifle.launch.py` 启动后依次执行：

1. 启动 Gazebo Sim 空世界（默认暂停），生成 `wheel_leg_robot` 到 `(0, 0, 0.234)`。
2. 启动 `robot_state_publisher` 和 `ros_gz_bridge`（桥接 `/imu`、`/clock`）。
3. 使用 `spawner --inactive` 加载并配置全部控制器。
4. `startup_activator` 调用 `/controller_manager/switch_controller` 激活控制器，并调用 Gazebo `/world/empty/control` 解除暂停。
5. `controller_node` 等待 `/joint_states` 和六个关节控制器话题就绪后开始 LQR 控制。
6. `plotter_node` 开始记录 `/rifle/debug_state`；可选启动 `teleop_twist_keyboard`。

---

## 环境与依赖

### 推荐环境

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Sim 8（Harmonic）
- C++17 编译器（GCC 13）
- Eigen3
- Cairo（仅 `plotter_node` 绘图使用）

### 安装依赖

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-forward-command-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-controller-manager-msgs \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard \
  libeigen3-dev \
  libcairo2-dev
```

若需要使用 `teleop_twist_keyboard` 弹窗，还需要安装 `xterm`。

### ROS 2 依赖

- `rclcpp`、`std_msgs`、`sensor_msgs`、`geometry_msgs`、`nav_msgs`、`controller_manager_msgs`
- `ros_gz_sim`、`ros_gz_bridge`
- `controller_manager`、`joint_state_broadcaster`、`forward_command_controller`
- `robot_state_publisher`、`xacro`
- `teleop_twist_keyboard`

---

## 快速开始

### 1. 克隆并编译

```bash
git clone https://github.com/Alexei-the-rookie/rifle_simulation.git ~/rifle_ws
cd ~/rifle_ws

source /opt/ros/jazzy/setup.bash
colcon build --packages-select rifle
source install/setup.bash
```

### 2. 启动仿真

```bash
ros2 launch rifle rifle.launch.py
```

### 3. 无界面启动（服务器 / 容器）

```bash
ros2 launch rifle rifle.launch.py gz_args:='-s empty.sdf' teleop:=false
```

> Gazebo 启动时默认处于暂停状态，`startup_activator` 会在控制器激活后自动解除暂停。
> 如果手动运行 `gz sim`，请确保控制器激活完成后再解除暂停，否则机器人会在无控制状态下倒下。

---

## 启动参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gz_args` | `empty.sdf` | 传给 `gz sim` 的参数；`-s empty.sdf` 为无界面模式，也可指定自定义世界文件 |
| `teleop` | `true` | 是否在 `xterm` 中启动 `teleop_twist_keyboard` 键盘遥控 |

示例：

```bash
# 无界面，不启动键盘遥控
ros2 launch rifle rifle.launch.py gz_args:='-s empty.sdf' teleop:=false

# 带图形界面，但不启动键盘遥控
ros2 launch rifle rifle.launch.py teleop:=false

# 使用自定义 world
ros2 launch rifle rifle.launch.py gz_args:='-s my_world.sdf'
```

---

## 目录结构

```text
rifle_ws/
├── README.md
└── src/
    └── rifle/
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        │   └── controllers.yaml              # 100 Hz ros2_control 控制器配置
        ├── launch/
        │   └── rifle.launch.py               # 一键启动 Gazebo + 控制器 + 绘图 + 遥控
        ├── src/
        │   ├── controller_node.cpp/.h        # 核心 LQR 控制、运动控制、里程计
        │   ├── startup_activator.cpp         # 激活控制器并解除 Gazebo 暂停
        │   └── plotter_node.cpp              # 记录 /rifle/debug_state 并绘制 PNG 曲线
        └── urdf/
            ├── bot_with_sensors.xacro        # 含 IMU 的机器人总装
            ├── wheel_leg_initial_pose.xacro  # 机体、左右腿与 ros2_control 接口
            └── leg_initial_pose_module.xacro # 腿部几何、质量、惯量与关节限位宏
```

---

## 运动控制

### 键盘遥控

启动完成后，在 `xterm` 窗口中操作 `teleop_twist_keyboard`：

```text
   u    i    o
   j    k    l
   m    ,    .
```

- `i` / `,`：前进 / 后退
- `j` / `l`：左转 / 右转
- `k`：停止
- `q` / `z`：整体增减最大速度
- `w` / `x`：增减线速度
- `e` / `c`：增减角速度

### 通过话题控制

```bash
# 前进
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.0}}"

# 前进并转向
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.4}, angular: {z: 1.0}}"

# 后退并反向转向
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.3}, angular: {z: -0.8}}"

# 停车
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

命令说明：

- `/cmd_vel` 指令为**保持型**，控制器不会自动超时清零；停车时需要显式发送零速度，或在键盘遥控窗口按 `k`。
- 指令幅值会被限幅：
  - 最大线速度：`0.8 m/s`
  - 最大偏航角速度：`2.0 rad/s`
- 参考速度经过平滑模型处理，带有加速度和加加速度限制，避免姿态前馈突变。

---

## 控制原理

### 1. 虚拟腿建模

左右腿结构完全相同并镜像布置，大腿与小腿参数为：

- 大腿长度 `l1 = 0.230 m`
- 小腿长度 `l2 = 0.287 m`
- 轮子半径 `R_w = 0.058 m`

将髋关节角 `q1`、膝关节角 `q2` 映射为虚拟腿长度 `L` 与虚拟腿角 `theta_leg`：

```text
x = -l1 * sin(q1) - l2 * sin(q1 + q2)
z = -l1 * cos(q1) - l2 * cos(q1 + q2)
L = sqrt(x^2 + z^2)
theta_leg = atan2(-x, -z)
```

标称平衡腿长：

```text
L_ref = 0.176 m
```

在 `L_ref` 下，机体水平时的重力自平衡虚拟腿角由数值求解得到：

```text
theta_ref ≈ -0.1474 rad  (约 -8.44°)
```

对应静态重力前馈为：

```text
u_ff = [F ≈ 77.94 N, Tv = 0 Nm, Tw = 0 Nm]
```

其中 `F` 为每条虚拟腿的推力，`Tv` 为每条虚拟腿的力矩，`Tw` 为每个轮子的驱动力矩。

### 2. 对称 LQR 控制

控制器取广义坐标：

```text
q = [L, theta_leg, theta_w, phi]
```

对应状态向量：

```text
s = [L, Ldot, theta_leg, dtheta_leg, theta_w, dtheta_w, phi, dphi]
```

`theta_w` 为轮子转角，`phi` 为机体俯仰角。控制器初始化时根据质量、惯量和几何参数数值线性化得到平面 4 自由度动力学模型 `A/B`，并求解连续时间 LQR 代数 Riccati 方程：

```text
Q = diag([100.0, 10.0, 2.5, 0.25, 0.0, 0.01, 5.0, 0.5])
R = diag([0.01, 10.0, 1.0])
```

- 轮子绝对位置权重为 `0`，采用纯速度环，避免速度跟踪时的位置误差造成轮速超调。
- 轮速误差由 `Q[5] = 0.01` 控制，兼顾响应速度与轮速模态阻尼。

LQR 输出对称输入 `[F, Tv, Tw]`，再通过当前髋/膝关节雅可比分配到左右腿各关节：

```text
tau_leg = J^T @ [F_leg, Tv_leg]
```

右侧关节按镜像关系处理，右轮力矩命令取反。

### 3. 加速度前馈与腿部机动

初始化时，控制器利用线性化模型求解“每 `1 m/s²` 前向加速度”对应的准稳态解：

```text
z = [dL, dtheta_leg, dphi, dF, dTv, dTw]
```

约束条件：

```text
[Lddot, theta_leg_ddot, theta_w_ddot, phiddot] = [0, 0, 1/R_w, 0]
```

采用加权最小范数解，并将俯仰变化权重设得较大（`w_phi = 10`），使加速时优先通过虚拟腿倾角和腿长变化来调整重心，而不是大幅倾斜机体。自动求解得到的系数（每 `1 m/s²`）为：

```text
dL      ≈ -0.01146 m
dtheta  ≈ +0.14036 rad
dphi    ≈ +0.0136 rad
dF      ≈ -0.0016 N
dTv     ≈ -0.3245 Nm
dTw     ≈ +0.6279 Nm
```

这些量乘以 `accel_ff_scale = 0.6` 和当前参考加速度 `a_ref` 后，叠加到 LQR 状态参考与输入前馈中：

```text
L_ref_dyn      = L_ref + dL * a_ff
theta_ref_dyn  = theta_ref + dtheta * a_ff
phi_ref_dyn    = dphi * a_ff
u_ff_dyn       = u_ff + [dF, dTv, dTw] * a_ff
```

速度参考由平滑模型生成：

```text
a_des = clip(ref_speed_kp * (cmd_linear - v_ref), ±max_linear_accel)
a_ref += clip(a_des - a_ref, ±max_linear_jerk * dt)
v_ref += a_ref * dt
```

因此加减速时，LQR 会同时驱动虚拟腿姿态和轮子力矩，使机动响应更灵敏，同时保持机体接近水平。

### 4. 偏航、剪刀模态与 Roll

- **偏航角速度 PI**：根据 IMU `yaw_vel` 与 `yaw_rate_ref` 的误差生成差动轮力矩 `Tw_diff`，左右轮分别施加 `-Tw_diff` / `+Tw_diff`。
- **剪刀模态 PD**：根据左右虚拟腿角差 `theta_diff` 及其角速度差进行 PD 稳定；同时使用 `scissor_comp_gain` 前馈抵消差动轮力矩对剪刀模态的激励。
- **Roll PD**：根据 IMU `roll` / `roll_vel` 生成左右腿支撑力差 `F_roll = 1000 * roll + 50 * roll_vel`，限幅后分配到左右虚拟腿推力。

### 5. 里程计

`/odom` 以 20 Hz 发布：

- 姿态四元数来自 IMU。
- 航向角 `yaw` 来自 IMU。
- 线速度由左右轮滚动角速度平均值乘以轮半径得到。
- 位置在世界系中按当前航向积分：

```text
odom_x += v * cos(yaw) * dt
odom_y += v * sin(yaw) * dt
```

- 角速度为 IMU 的 yaw 角速度。

> `/odom` 是基于轮速和 IMU 航向的近似平面里程计，不包含打滑估计、地形建模或 SLAM 校正，长时间运行会产生累积漂移。本仿真主要用于控制算法验证，而非精确定位。

---

## 主要参数

核心参数位于 [`src/rifle/src/controller_node.h`](src/rifle/src/controller_node.h) 和 [`src/rifle/src/controller_node.cpp`](src/rifle/src/controller_node.cpp)。

### 物理参数

| 参数 | 数值 | 说明 |
|---|---:|---|
| `m_b` | `15.0 kg` | 机体质量 |
| `m_thigh` / `m_shank` | `1.02 / 1.027 kg` | 单侧大腿 / 小腿质量 |
| `m_w` | `0.982 kg` | 单个轮子质量 |
| `l_thigh` / `l_shank` | `0.230 / 0.287 m` | 大腿 / 小腿长度 |
| `R_w` | `0.058 m` | 轮子半径 |
| `body_com_height` | `0.05 m` | 机体质心高度（相对髋轴） |
| `I_b` / `I_thigh` / `I_shank` / `I_w` | `0.1125 / 0.009 / 0.009 / 0.001 kg·m²` | 各部件俯仰惯量 |
| `target_height` / `L_ref` | `0.176 m` | 标称虚拟腿长 |

### 运动控制参数

| 参数 | 数值 | 说明 |
|---|---:|---|
| `max_linear_speed` | `0.80 m/s` | 最大线速度 |
| `max_angular_speed` | `2.0 rad/s` | 最大偏航角速度 |
| `max_linear_accel` | `1.2 m/s²` | 参考线加速度上限 |
| `max_angular_accel` | `4.0 rad/s²` | 参考角加速度上限 |
| `max_linear_jerk` | `20.0 m/s³` | 参考加加速度上限 |
| `ref_speed_kp` | `8.0 1/s` | 速度参考模型比例增益 |
| `accel_ff_scale` | `0.6` | 加速度前馈比例系数 |
| `kp_yaw_rate` | `3.0 Nm/(rad/s)` | 偏航角速度 P 增益 |
| `ki_yaw_rate` | `4.0 Nm/rad` | 偏航角速度 I 增益 |
| `max_tw_diff` | `6.0 Nm` | 差动轮力矩限幅 |
| `kp_theta_diff` | `20.0 Nm/rad` | 剪刀模态角度 P 增益 |
| `kd_theta_diff` | `2.5 Nm·s/rad` | 剪刀模态角速度 D 增益 |

### 关节与控制器限位

| 关节 / 项目 | 范围 / 限幅 |
|---|---|
| 髋关节角度 | `-2.6 ~ -0.5 rad` |
| 膝关节角度 | `0.5 ~ 3.0 rad` |
| 髋关节力矩 | `±30 Nm` |
| 膝关节力矩 | `±50 Nm` |
| 轮关节力矩 | `±15 Nm` |
| 髋/膝关节速度 | `±10 rad/s` |
| 轮关节 | `continuous` |
| `controller_manager` 更新频率 | `100 Hz` |
| 初始生成高度 | `z = 0.234 m` |

> 若修改 `target_height`，需要同步修改 URDF 中的 `virtual_leg_target_length` 与 `rifle.launch.py` 中 `create` 的 `-z` 高度，并重新验证平衡点、重力前馈和 LQR。

---

## ROS 接口

### 订阅

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 线速度 `linear.x` 与偏航角速度 `angular.z` |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo IMU，用于姿态与角速度 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 关节位置、速度、力矩反馈 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo 仿真时钟 |

### 发布

| 话题 | 类型 | 频率 / 说明 |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | 20 Hz 平面里程计 |
| `/rifle/debug_state` | `std_msgs/msg/Float64MultiArray` | 调试状态，供 `plotter_node` 记录 |
| `/left_hip_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 左髋力矩命令 [Nm] |
| `/left_knee_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 左膝力矩命令 [Nm] |
| `/left_wheel_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 左轮力矩命令 [Nm] |
| `/right_hip_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 右髋力矩命令 [Nm] |
| `/right_knee_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 右膝力矩命令 [Nm] |
| `/right_wheel_joint_controller/commands` | `std_msgs/msg/Float64MultiArray` | 右轮力矩命令 [Nm] |

### 服务调用

- `startup_activator` 调用 `/controller_manager/switch_controller` 激活全部控制器；
- 通过 `gz service -s /world/empty/control` 解除 Gazebo 暂停。

---

## 数据记录与绘图

`plotter_node` 订阅 `/rifle/debug_state`，在节点退出（`Ctrl+C`）时于当前工作目录生成：

- `rifle_simulation_data.txt`：逗号分隔的遥测数据（含时间、虚拟腿状态、LQR 输出、实际关节力矩、虚拟腿长度）。
- `rifle_simulation_plot.png`：使用 Cairo 绘制的多子图曲线，包括机体俯仰、俯仰角速度、虚拟腿角、轮力矩、虚拟髋力矩、虚拟腿长、轮速、实际髋/膝力矩等。

`/rifle/debug_state` 消息字段顺序（共 33 个 `double`）：

| 索引 | 内容 |
|---|---|
| `0` | 时间戳 |
| `1..10` | `theta_bl, dtheta_bl, theta_br, dtheta_br, theta_wl, dtheta_wl, theta_wr, dtheta_wr, theta_b, dtheta_b` |
| `11..20` | 10 维参考状态（用于格式兼容，绘图节点未使用） |
| `21..24` | `Tv_l, Tv_r, Tw_l, Tw_r` |
| `25..30` | 左右髋、膝、轮实际力矩命令 |
| `31..32` | `L_virtual_l, L_virtual_r` |

---

## 已验证行为

在无界面 Gazebo（`gz_args:='-s empty.sdf' teleop:=false`，100 Hz 控制）下验证：

- 初始静态平衡：pitch 保持在 `0°` 附近（稳态约 `0.01°`），虚拟腿长 `L ≈ 0.176 m`，腿角接近平衡参考值。
- 速度控制：发送 `linear.x = 0.3 m/s, angular.z = 0.2 rad/s` 指令后机器人稳定跟踪，`/odom` 正常更新（测试中约 5 s 后到达 `x ≈ 1.33 m, y ≈ 0.50 m`）。
- 仿真日志无控制器错误、无进程崩溃，全部控制力矩均在限幅内。
- 退出时 `plotter_node` 正常保存 `rifle_simulation_data.txt` 与 `rifle_simulation_plot.png`。

正常启动时日志应包含类似信息：

```text
LQR增益矩阵计算成功
K矩阵维度: 3x8 | 平衡参考: L_ref=0.176 m, theta_ref=-0.1474 rad, u_ff=[F=77.94 N, Tv=0.00 Nm]
LQR除轮子位置零模态外稳定（纯速度控制）
Gazebo 仿真已解除暂停
控制器已激活: joint_state_broadcaster, ...
所有关节控制器已连接，开始执行 LQR 控制！
```

---

## 常见问题

### 1. Gazebo 一直暂停，机器人不动

- 确认日志中 `startup_activator` 已成功激活控制器并打印 `Gazebo 仿真已解除暂停`。
- 若手动运行 `gz sim`，需要在控制器激活后再解除暂停。

### 2. 机器人启动后立即倒下

- 确认 `controllers.yaml` 已安装到 `install/rifle/share/rifle/config/`。
- 检查 `robot_description` 是否正常加载，`/imu` 与 `/joint_states` 是否有数据。
- 确认初始生成高度为 `z = 0.234`，URDF 中 `virtual_leg_target_length` 为 `0.176`。

### 3. `teleop_twist_keyboard` 窗口没有弹出

- 系统可能未安装 `xterm`。可直接使用 `ros2 topic pub` 示例控制，或添加 `teleop:=false` 关闭该节点。

### 4. `/odom` 轨迹漂移

- `/odom` 是基于轮速和 IMU 航向的近似里程计，长时间运行存在累积误差，属于当前仿真的预期限制。

### 5. 编译时找不到 Cairo

- 安装开发包：`sudo apt install libcairo2-dev`。
- 若仅需要控制器而不需要绘图，可在 `CMakeLists.txt` 中调整 `plotter_node` 的构建与安装。

---

## 当前限制与后续方向

- 控制器采用左右对称的平面 4 自由度虚拟腿模型；偏航采用独立 PI + 剪刀模态 PD，并非完整三维全身动力学控制。
- 仅支持平衡与速度控制，不支持主动变高度、跳跃、坡面/扰动自适应或打滑估计。
- `/cmd_vel` 无自动超时停车保护，输入设备断开时需要外部看门狗或显式发送零速度。
- 尚未提供真实硬件发送接口，当前仅使用 Gazebo `ros2_control` effort 接口。
- 后续可扩展偏航与左右腿差动模态的联合 LQR，以提升转向机动性。

---

## License

Apache-2.0
