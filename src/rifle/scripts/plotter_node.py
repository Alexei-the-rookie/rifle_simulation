#!/usr/bin/python3
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import matplotlib.pyplot as plt
import numpy as np

class PlotterNode(Node):
    def __init__(self):
        super().__init__('plotter_node')
        self.sub = self.create_subscription(
            Float64MultiArray,
            '/rifle/debug_state',
            self.callback,
            100)

        # Buffer
        self.times = []
        self.states = [] # 10 dim
        self.us = [] # 4 dim
        self.torques = [] # 6 dim
        self.virtual_legs = [] # 2 dim

        self.t0 = None

        self.get_logger().info("Plotter Node Started. Recording data... Press Ctrl+C to stop and plot.")

    def callback(self, msg):
        data = msg.data
        if len(data) < 33:
            return

        t = data[0]
        # Normalize time to start from 0
        if self.t0 is None:
            self.t0 = t

        self.times.append(t - self.t0)
        self.states.append(data[1:11])
        self.us.append(data[21:25])
        self.torques.append(data[25:31])
        self.virtual_legs.append(data[31:33])

    def save_and_plot(self):
        if not self.times:
            self.get_logger().warn("No data recorded!")
            return

        self.get_logger().info(f"Saving plots for {len(self.times)} data points...")

        times = np.array(self.times)
        states = np.array(self.states)
        us = np.array(self.us)
        torques = np.array(self.torques)
        vlegs = np.array(self.virtual_legs)

        # Save data to txt file
        log_filename = 'rifle_simulation_data.txt'
        self.get_logger().info(f"Saving data to {log_filename}...")
        try:
            # Combine all data into one large matrix
            # times: (N,), states: (N, 10), us: (N, 4), torques: (N, 6), vlegs: (N, 2)
            all_data = np.hstack((
                times.reshape(-1, 1),
                states,
                us,
                torques,
                vlegs
            ))

            # Create a header string
            header = (
                "time, "
                "st_l_leg_ang, st_l_leg_ang_vel, st_r_leg_ang, st_r_leg_ang_vel, "
                "st_l_wheel_pos, st_l_wheel_vel, st_r_wheel_pos, st_r_wheel_vel, "
                "st_body_pitch, st_body_pitch_rate, "
                "u_l_virt_hip, u_r_virt_hip, u_l_wheel, u_r_wheel, "
                "tau_l_hip, tau_l_knee, tau_l_wheel, tau_r_hip, tau_r_knee, tau_r_wheel, "
                "vleg_l_len, vleg_r_len"
            )

            # Save using numpy
            np.savetxt(log_filename, all_data, fmt='%.6f', header=header, delimiter=',')
            self.get_logger().info(f"Data saved successfully to {log_filename}")
        except Exception as e:
            self.get_logger().error(f"Failed to save data: {e}")

        fig, axs = plt.subplots(5, 2, figsize=(15, 25))

        # 1. Body Pitch
        axs[0, 0].plot(times, states[:, 8], label='Pitch (rad)')
        axs[0, 0].set_title('Body Pitch')
        axs[0, 0].set_ylim(-1.5, 1.5) # Fixed range
        axs[0, 0].legend()
        axs[0, 0].grid(True)

        # 2. Body Pitch Rate
        axs[0, 1].plot(times, states[:, 9], label='Pitch Rate (rad/s)', color='orange')
        axs[0, 1].set_title('Body Pitch Rate')
        axs[0, 1].set_ylim(-10, 10) # Expanded range
        axs[0, 1].legend()
        axs[0, 1].grid(True)

        # 3. Virtual Leg Angles
        axs[1, 0].plot(times, states[:, 0], label='L Leg Angle')
        axs[1, 0].plot(times, states[:, 2], label='R Leg Angle')
        axs[1, 0].set_title('Virtual Leg Angles')
        axs[1, 0].legend()
        axs[1, 0].grid(True)

        # 4. Wheel Output Torques (LQR u)
        axs[1, 1].plot(times, us[:, 2], label='L Wheel Torque (u)')
        axs[1, 1].plot(times, us[:, 3], label='R Wheel Torque (u)')
        axs[1, 1].set_title('LQR Output: Wheel Torques')
        axs[1, 1].set_ylim(-100, 100) # Fixed range
        axs[1, 1].legend()
        axs[1, 1].grid(True)

        # 5. Virtual Leg Torques (LQR u)
        axs[2, 0].plot(times, us[:, 0], label='L Leg Virtual Torque')
        axs[2, 0].plot(times, us[:, 1], label='R Leg Virtual Torque')
        axs[2, 0].set_title('LQR Output: Virtual Hip Torques')
        axs[2, 0].set_ylim(-100, 100) # Fixed range
        axs[2, 0].legend()
        axs[2, 0].grid(True)

        # 6. Virtual Leg Lengths
        axs[2, 1].plot(times, vlegs[:, 0], label='L Leg Length')
        axs[2, 1].plot(times, vlegs[:, 1], label='R Leg Length')
        axs[2, 1].axhline(y=0.176, color='r', linestyle='--', label='Target')
        axs[2, 1].set_title('Virtual Leg Lengths')
        axs[2, 1].legend()
        axs[2, 1].grid(True)

        # 7. Wheel Speed
        axs[3, 0].plot(times, states[:, 5], label='L Wheel Vel')
        axs[3, 0].plot(times, states[:, 7], label='R Wheel Vel')
        axs[3, 0].set_title('Wheel Velocities')
        axs[3, 0].legend()
        axs[3, 0].grid(True)

        # 8. Actual Joint Torques (Hip)
        axs[3, 1].plot(times, torques[:, 0], label='L Hip Torque')
        axs[3, 1].plot(times, torques[:, 3], label='R Hip Torque')
        axs[3, 1].set_title('Actual Hip Torques')
        axs[3, 1].legend()
        axs[3, 1].grid(True)

        # 9. Actual Joint Torques (Knee)
        axs[4, 0].plot(times, torques[:, 1], label='L Knee Torque')
        axs[4, 0].plot(times, torques[:, 4], label='R Knee Torque')
        axs[4, 0].set_title('Actual Knee Torques')
        axs[4, 0].legend()
        axs[4, 0].grid(True)

        # Turn off the unused subplot
        axs[4, 1].axis('off')

        plt.tight_layout()
        filename = 'rifle_simulation_plot.png'
        plt.savefig(filename)
        self.get_logger().info(f"Plot saved to {filename}")

        # Try to show, but this might fail if no X server, so we wrap it
        try:
            plt.show()
        except Exception as e:
            self.get_logger().warn(f"Could not show plot window: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PlotterNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save_and_plot()
        # Clean shutdown
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()

