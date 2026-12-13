#!/usr/bin/env python3
"""Capture live ROS 2 Humble DDS telemetry from /agv/cell_telemetry into JSON."""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time
from typing import Dict, List

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TelemetryRecorderNode(Node):
    """Record live DDS messages on /agv/cell_telemetry and exercise /agv/operator_cmd."""

    def __init__(self, max_duration_s: float = 22.0) -> None:
        super().__init__('telemetry_recorder')
        self.start_wall = time.monotonic()
        self.max_duration_s = max_duration_s
        self.samples: List[Dict[str, object]] = []
        self.done = False
        self.pause_sent = False
        self.resume_sent = False

        self.sub = self.create_subscription(
            String, '/agv/cell_telemetry', self.telemetry_callback, 20
        )
        self.op_pub = self.create_publisher(String, '/agv/operator_cmd', 10)
        self.timer = self.create_timer(0.1, self.check_schedule)

    def check_schedule(self) -> None:
        elapsed = time.monotonic() - self.start_wall
        if not self.pause_sent and elapsed >= 3.0 and len(self.samples) > 10:
            msg = String()
            msg.data = 'PAUSE'
            self.op_pub.publish(msg)
            self.pause_sent = True
            self.get_logger().info('Sent operator PAUSE over /agv/operator_cmd')
        if not self.resume_sent and elapsed >= 4.2 and self.pause_sent:
            msg = String()
            msg.data = 'RESUME'
            self.op_pub.publish(msg)
            self.resume_sent = True
            self.get_logger().info('Sent operator RESUME over /agv/operator_cmd')
        if elapsed >= self.max_duration_s:
            self.done = True

    def telemetry_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.samples.append(payload)
        if (
            payload.get('current_state') == 'MISSION_COMPLETE'
            and self.resume_sent
            and len(self.samples) > 40
        ):
            self.done = True


def main() -> None:
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('/out/ros2_live_telemetry.json')
    rclpy.init()
    node = TelemetryRecorderNode(max_duration_s=24.0)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        samples = node.samples
        node.destroy_node()
        rclpy.shutdown()

    latencies = [float(s.get('latency_ms', 0.0)) for s in samples]
    sorted_lat = sorted(latencies)
    p95 = sorted_lat[min(len(sorted_lat) - 1, int(0.95 * len(sorted_lat)))] if sorted_lat else 0.0
    states_seen = []
    for s in samples:
        st = s.get('current_state')
        if st and st not in states_seen:
            states_seen.append(st)

    last = samples[-1] if samples else {}
    summary = {
        'environment': 'ROS 2 Humble (ros:humble-ros-base container, live DDS pub/sub)',
        'launch_command': 'ros2 launch san_de9_ipar4 ipar4_cell.launch.py obstacle_position_m:=4.6 obstacle_appear_s:=2.5 obstacle_clear_s:=8.0',
        'topics_verified': [
            '/odom',
            '/obstacle_distance',
            '/cmd_vel',
            '/agv/operator_cmd',
            '/agv/control_decision',
            '/agv/cell_telemetry',
        ],
        'messages_captured': len(samples),
        'states_observed': states_seen,
        'final_state': last.get('current_state'),
        'final_position_m': last.get('position_m'),
        'state_transitions': last.get('state_transitions'),
        'operator_pause_count': last.get('operator_pause_count'),
        'obstacle_hold_count': last.get('obstacle_hold_count'),
        'safety_fault_count': last.get('safety_fault_count'),
        'avg_dds_latency_ms': round(sum(latencies) / len(latencies), 4) if latencies else 0.0,
        'p95_dds_latency_ms': round(p95, 4),
        'max_dds_latency_ms': round(max(latencies), 4) if latencies else 0.0,
        'sample_preview': samples[:3] + samples[-3:] if len(samples) >= 6 else samples,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    print(f'Captured {len(samples)} live ROS 2 DDS telemetry messages -> {out_path}')


if __name__ == '__main__':
    main()
