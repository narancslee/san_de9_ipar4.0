"""ROS 2 Humble 20 Hz AGV plant and sensor simulator node."""

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32

from san_de9_ipar4.core_logic import AGVSimulatorConfig, AGVSimulatorCore


class AGVSimulatorNode(Node):
    """Simulate a 1D intralogistics AGV with noisy sensors and fault injection."""

    def __init__(self) -> None:
        super().__init__('agv_simulator')

        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('odom_noise_std', 0.008)
        self.declare_parameter('obstacle_noise_std', 0.015)
        self.declare_parameter('obstacle_position_m', 4.2)
        self.declare_parameter('obstacle_appear_s', -1.0)
        self.declare_parameter('obstacle_clear_s', -1.0)
        self.declare_parameter('fault_inject_after_s', -1.0)
        self.declare_parameter('fault_clear_after_s', -1.0)
        self.declare_parameter('fault_target', 'obstacle')
        self.declare_parameter('random_seed', 42)

        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        dt_s = 1.0 / max(1.0, rate_hz)

        config = AGVSimulatorConfig(
            dt_s=dt_s,
            odom_noise_std=float(self.get_parameter('odom_noise_std').value),
            obstacle_noise_std=float(
                self.get_parameter('obstacle_noise_std').value
            ),
            obstacle_position_m=float(
                self.get_parameter('obstacle_position_m').value
            ),
            obstacle_appear_s=float(
                self.get_parameter('obstacle_appear_s').value
            ),
            obstacle_clear_s=float(
                self.get_parameter('obstacle_clear_s').value
            ),
            fault_inject_after_s=float(
                self.get_parameter('fault_inject_after_s').value
            ),
            fault_clear_after_s=float(
                self.get_parameter('fault_clear_after_s').value
            ),
            fault_target=str(self.get_parameter('fault_target').value),
            random_seed=int(self.get_parameter('random_seed').value),
        )
        self.core = AGVSimulatorCore(config)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.obstacle_pub = self.create_publisher(
            Float32, '/obstacle_distance', 10
        )
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        self.timer = self.create_timer(dt_s, self.timer_callback)
        self.get_logger().info(
            f'AGV simulator started at {rate_hz:.1f} Hz '
            f'(odom_noise_std={config.odom_noise_std:.3f} m, '
            f'obstacle_noise_std={config.obstacle_noise_std:.3f} m, '
            f'obstacle_window=[{config.obstacle_appear_s}, '
            f'{config.obstacle_clear_s}] s, '
            f'fault_inject_after_s={config.fault_inject_after_s} s)'
        )

    def cmd_vel_callback(self, msg: Twist) -> None:
        """Store the latest commanded linear velocity."""
        self.core.set_command(msg.linear.x)

    def timer_callback(self) -> None:
        """Advance simulation and publish /odom and /obstacle_distance."""
        step_out = self.core.step()
        now = self.get_clock().now()

        if step_out.odom_position_m is not None:
            odom = Odometry()
            odom.header.stamp = now.to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = step_out.odom_position_m
            odom.pose.pose.orientation.w = 1.0
            odom.twist.twist.linear.x = step_out.true_velocity_mps
            self.odom_pub.publish(odom)

        if step_out.obstacle_distance_m is not None:
            obs_msg = Float32()
            obs_msg.data = float(step_out.obstacle_distance_m)
            self.obstacle_pub.publish(obs_msg)


def main(args=None) -> None:
    """Entry point for the agv_simulator ROS 2 node."""
    rclpy.init(args=args)
    node = AGVSimulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
