"""ROS 2 Humble cell supervisor node for latency and state telemetry."""

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from san_de9_ipar4.core_logic import CellSupervisorCore


class CellSupervisorNode(Node):
    """Supervise the AGV cell, compute end-to-end latency, and emit telemetry."""

    def __init__(self) -> None:
        super().__init__('cell_supervisor')

        self.core = CellSupervisorCore()

        self.decision_sub = self.create_subscription(
            String, '/agv/control_decision', self.decision_callback, 10
        )
        self.telemetry_pub = self.create_publisher(
            String, '/agv/cell_telemetry', 10
        )
        self.get_logger().info(
            'Cell supervisor started; listening on /agv/control_decision'
        )

    def decision_callback(self, msg: String) -> None:
        """Process control decision JSON and publish aggregated telemetry."""
        rx_ns = time.time_ns()
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warning(f'Invalid decision JSON received: {exc}')
            return

        now_s = self.get_clock().now().nanoseconds / 1e9
        telemetry = self.core.process_decision(
            decision_payload=payload,
            received_time_ns=rx_ns,
            timestamp_s=now_s,
        )

        out_msg = String()
        out_msg.data = json.dumps(telemetry.to_dict(), sort_keys=True)
        self.telemetry_pub.publish(out_msg)


def main(args=None) -> None:
    """Entry point for the cell_supervisor ROS 2 node."""
    rclpy.init(args=args)
    node = CellSupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
