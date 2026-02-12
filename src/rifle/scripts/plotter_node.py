#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import matplotlib.pyplot as plt
import numpy as np
import sys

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

        fig, axs = plt.subplots(4, 2, figsize=(15, 20))

        # 1. Body Pitch
        axs[0, 0].plot(times, states[:, 8], label='Pitch (rad)')
        axs[0, 0].plot(times, states[:, 9], label='Pitch Rate (rad/s)')
        axs[0, 0].set_title('Body Pitch & Rate')
        axs[0, 0].legend()
        axs[0, 0].grid(True)

        # 2. Virtual Leg Angles
        axs[0, 1].plot(times, states[:, 0], label='L Leg Angle')
        axs[0, 1].plot(times, states[:, 2], label='R Leg Angle')
        axs[0, 1].set_title('Virtual Leg Angles')
        axs[0, 1].legend()
        axs[0, 1].grid(True)

        # 3. Wheel Output Torques (LQR u)
        axs[1, 0].plot(times, us[:, 2], label='L Wheel Torque (u)')
        axs[1, 0].plot(times, us[:, 3], label='R Wheel Torque (u)')
        axs[1, 0].set_title('LQR Output: Wheel Torques')
        axs[1, 0].legend()
        axs[1, 0].grid(True)

        # 4. Virtual Leg Torques (LQR u)
        axs[1, 1].plot(times, us[:, 0], label='L Leg Virtual Torque')
        axs[1, 1].plot(times, us[:, 1], label='R Leg Virtual Torque')
        axs[1, 1].set_title('LQR Output: Virtual Hip Torques')
        axs[1, 1].legend()
        axs[1, 1].grid(True)

        # 5. Virtual Leg Lengths
        axs[2, 0].plot(times, vlegs[:, 0], label='L Leg Length')
        axs[2, 0].plot(times, vlegs[:, 1], label='R Leg Length')
        axs[2, 0].axhline(y=0.35, color='r', linestyle='--', label='Target')
        axs[2, 0].set_title('Virtual Leg Lengths')
        axs[2, 0].legend()
        axs[2, 0].grid(True)

        # 6. Wheel Speed
        axs[2, 1].plot(times, states[:, 5], label='L Wheel Vel')
        axs[2, 1].plot(times, states[:, 7], label='R Wheel Vel')
        axs[2, 1].set_title('Wheel Velocities')
        axs[2, 1].legend()
        axs[2, 1].grid(True)

        # 7. Actual Joint Torques (Hip)
        axs[3, 0].plot(times, torques[:, 0], label='L Hip Torque')
        axs[3, 0].plot(times, torques[:, 3], label='R Hip Torque')
        axs[3, 0].set_title('Actual Hip Torques')
        axs[3, 0].legend()
        axs[3, 0].grid(True)

        # 8. Actual Joint Torques (Knee)
        axs[3, 1].plot(times, torques[:, 1], label='L Knee Torque')
        axs[3, 1].plot(times, torques[:, 4], label='R Knee Torque')
        axs[3, 1].set_title('Actual Knee Torques')
        axs[3, 1].legend()
        axs[3, 1].grid(True)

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
    except KeyboardInterrupt:
        pass
    finally:
        node.save_and_plot()
        # Clean shutdown
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()

