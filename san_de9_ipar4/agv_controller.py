"""ROS 2 Humble AGV controller node with safety hysteresis and operator control."""

import json
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, String

from san_de9_ipar4.core_logic import (
    AGVConfig,
    AGVControllerCore,
    SensorSnapshot,
)


class AGVControllerNode(Node):
    """Execute multi-station AGV tracking, obstacle safety, watchdog, and operator commands."""

    def __init__(self) -> None:
        super().__init__('agv_controller')

        self.declare_parameter('stations', [2.5, 5.5, 8.0])
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('kp', 0.85)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('slowdown_speed', 0.35)
        self.declare_parameter('goal_tolerance_m', 0.06)
        self.declare_parameter('slowdown_zone_m', 1.60)
        self.declare_parameter('stop_zone_m', 0.75)
        self.declare_parameter('hysteresis_m', 0.09)
        self.declare_parameter('watchdog_timeout_s', 0.35)

        stations_param = self.get_parameter('stations').value
        stations = tuple(float(x) for x in stations_param)

        config = AGVConfig(
            stations=stations,
            kp=float(self.get_parameter('kp').value),
            max_speed=float(self.get_parameter('max_speed').value),
            slowdown_speed=float(self.get_parameter('slowdown_speed').value),
            goal_tolerance_m=float(
                self.get_parameter('goal_tolerance_m').value
            ),
            slowdown_zone_m=float(self.get_parameter('slowdown_zone_m').value),
            stop_zone_m=float(self.get_parameter('stop_zone_m').value),
            hysteresis_m=float(self.get_parameter('hysteresis_m').value),
            watchdog_timeout_s=float(
                self.get_parameter('watchdog_timeout_s').value
            ),
        )
        self.core = AGVControllerCore(config)

        self.latest_position: Optional[float] = None
        self.latest_odom_stamp_s: Optional[float] = None
        self.latest_odom_rx_ns: int = 0

        self.latest_obstacle_dist: Optional[float] = None
        self.latest_obstacle_stamp_s: Optional[float] = None
        self.latest_obstacle_rx_ns: int = 0

        self.last_logged_state: Optional[str] = None

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.obstacle_sub = self.create_subscription(
            Float32, '/obstacle_distance', self.obstacle_callback, 10
        )
        self.operator_sub = self.create_subscription(
            String, '/agv/operator_cmd', self.operator_cmd_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.decision_pub = self.create_publisher(
            String, '/agv/control_decision', 10
        )

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.timer = self.create_timer(1.0 / max(1.0, rate_hz), self.control_loop)
        self.get_logger().info(
            f'AGV controller started with stations={list(stations)}, '
            f'hysteresis={config.hysteresis_m:.2f} m, '
            f'watchdog={config.watchdog_timeout_s:.2f} s'
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def odom_callback(self, msg: Odometry) -> None:
        """Record the latest odometry pose and receipt timestamp."""
        self.latest_position = float(msg.pose.pose.position.x)
        self.latest_odom_stamp_s = self._now_s()
        self.latest_odom_rx_ns = time.time_ns()

    def obstacle_callback(self, msg: Float32) -> None:
        """Record the latest obstacle distance and receipt timestamp."""
        self.latest_obstacle_dist = float(msg.data)
        self.latest_obstacle_stamp_s = self._now_s()
        self.latest_obstacle_rx_ns = time.time_ns()

    def operator_cmd_callback(self, msg: String) -> None:
        """Accept operator commands (PAUSE, RESUME, RESET_FAULT) on /agv/operator_cmd."""
        accepted = self.core.queue_operator_command(msg.data)
        if accepted:
            self.get_logger().info(
                f'Operator command queued: {msg.data.strip().upper()}'
            )
        else:
            self.get_logger().warning(
                f'Ignored unknown operator command: {msg.data!r}'
            )

    def control_loop(self) -> None:
        """Evaluate core_logic step and publish /cmd_vel and decision JSON."""
        now_s = self._now_s()
        sensor_ts_ns = max(self.latest_odom_rx_ns, self.latest_obstacle_rx_ns)
        decision_ts_ns = time.time_ns()

        snapshot = SensorSnapshot(
            now_s=now_s,
            position_m=self.latest_position,
            odom_stamp_s=self.latest_odom_stamp_s,
            obstacle_distance_m=self.latest_obstacle_dist,
            obstacle_stamp_s=self.latest_obstacle_stamp_s,
        )
        decision = self.core.step(
            snapshot=snapshot,
            sensor_timestamp_ns=sensor_ts_ns,
            decision_timestamp_ns=decision_ts_ns,
        )

        cmd = Twist()
        cmd.linear.x = float(decision.cmd_vel_mps)
        self.cmd_pub.publish(cmd)

        decision_msg = String()
        decision_msg.data = json.dumps(decision.to_dict(), sort_keys=True)
        self.decision_pub.publish(decision_msg)

        if decision.state.value != self.last_logged_state:
            self.get_logger().info(
                f'State transition -> {decision.state.value} '
                f'(x={decision.position_m:.2f} m, '
                f'target={decision.target_station_m:.2f} m, '
                f'v={decision.cmd_vel_mps:.2f} m/s, '
                f'reason={decision.reason})'
            )
            self.last_logged_state = decision.state.value


def main(args=None) -> None:
    """Entry point for the agv_controller ROS 2 node."""
    rclpy.init(args=args)
    node = AGVControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
