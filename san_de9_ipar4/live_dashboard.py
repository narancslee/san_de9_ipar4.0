"""Lightweight ANSI terminal live dashboard for the san_de9_ipar4 AGV cell.

Supports two execution modes:
  1) ROS 2 mode (--ros): subscribes to /agv/cell_telemetry (std_msgs/String JSON).
  2) Standalone mode (--live-sim or --replay <csv>): renders directly from
     core_logic simulation or a recorded campaign CSV file.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys
import time
from typing import Dict, Optional

from san_de9_ipar4.core_logic import (
    AGVConfig,
    AGVControllerCore,
    AGVSimulatorConfig,
    AGVSimulatorCore,
    CellSupervisorCore,
    SensorSnapshot,
)


ANSI_RESET = '\033[0m'
ANSI_BOLD = '\033[1m'
ANSI_CLEAR = '\033[2J\033[H'

STATE_STYLES = {
    'IDLE': '\033[90m',
    'NAVIGATING': '\033[1;36m',
    'AVOIDING_SLOWDOWN': '\033[1;33m',
    'OBSTACLE_HOLD': '\033[1;31m',
    'OPERATOR_PAUSED': '\033[1;35m',
    'SAFETY_FAULT': '\033[1;97;41m',
    'MISSION_COMPLETE': '\033[1;32m',
}


def render_frame(
    telemetry: Dict[str, object],
    stations=(2.5, 5.5, 8.0),
    track_len_m: float = 8.5,
    width: int = 64,
    slowdown_zone_m: float = 1.60,
    stop_zone_m: float = 0.75,
) -> str:
    """Render a single ANSI dashboard frame from a telemetry dictionary."""
    pos = float(telemetry.get('position_m', 0.0))
    vel = float(telemetry.get('cmd_vel_mps', 0.0))
    obs_dist = float(telemetry.get('obstacle_distance_m', 99.0))
    state = str(telemetry.get('current_state', telemetry.get('state', 'IDLE')))
    t_s = float(telemetry.get('timestamp_s', telemetry.get('time_s', 0.0)))
    target = float(telemetry.get('target_station_m', stations[-1]))
    lat_ms = float(telemetry.get('latency_ms', 0.0))
    avg_lat = float(telemetry.get('avg_latency_ms', lat_ms))
    max_lat = float(telemetry.get('max_latency_ms', lat_ms))
    transitions = int(telemetry.get('state_transitions', 0))
    reason = str(telemetry.get('reason', ''))

    def m_to_col(m: float) -> int:
        return max(0, min(width - 1, int(round((m / track_len_m) * (width - 1)))))

    # Build 1D rail track with safety zones, stations, AGV, and obstacle.
    rail = ['─'] * width
    agv_col = m_to_col(pos)

    # Mark slowdown and stop zones ahead of AGV.
    slow_end = m_to_col(pos + slowdown_zone_m)
    stop_end = m_to_col(pos + stop_zone_m)
    for c in range(agv_col + 1, slow_end + 1):
        rail[c] = '·'
    for c in range(agv_col + 1, stop_end + 1):
        rail[c] = '!'

    # Mark stations on a separate marker line.
    station_line = [' '] * width
    for idx, st in enumerate(stations, start=1):
        sc = m_to_col(st)
        station_line[sc] = str(idx)
        if rail[sc] == '─':
            rail[sc] = '┴'

    # Mark obstacle if within track.
    obs_visible = obs_dist < 9.0
    if obs_visible:
        obs_col = m_to_col(pos + obs_dist)
        rail[obs_col] = 'X'

    rail[agv_col] = 'A'

    # Colorize rail symbols.
    colored_rail = []
    for ch in rail:
        if ch == 'A':
            colored_rail.append(f'\033[1;36mA{ANSI_RESET}')
        elif ch == 'X':
            colored_rail.append(f'\033[1;31mX{ANSI_RESET}')
        elif ch == '!':
            colored_rail.append(f'\033[31m!{ANSI_RESET}')
        elif ch == '·':
            colored_rail.append(f'\033[33m·{ANSI_RESET}')
        elif ch == '┴':
            colored_rail.append(f'\033[32m┴{ANSI_RESET}')
        else:
            colored_rail.append(ch)

    style = STATE_STYLES.get(state, '')
    state_badge = f'{style} {state} {ANSI_RESET}'

    obs_str = f'{obs_dist:.2f} m' if obs_visible else '> 9.0 m (clear)'
    lines = [
        f'{ANSI_BOLD}=== san_de9_ipar4 | Ipar 4.0 AGV-Cella Operátori Dashboard ==={ANSI_RESET}',
        f'Idő: {t_s:6.2f} s   |  Állapot: {state_badge}   |  Ok: {reason}',
        '',
        f'  Állomások:  {"".join(station_line)}  (1=2.5m  2=5.5m  3=8.0m)',
        f'  1D sín:    |{"".join(colored_rail)}|  0.0 m .. {track_len_m:.1f} m',
        '  Jelmagyarázat: A=AGV  !=stop zóna (≤0.75m)  ·=lassítás (≤1.60m)  X=akadály',
        '',
        f'  Pozíció:       {pos:6.3f} m   (Célállomás: {target:.2f} m)',
        f'  Sebesség:      {vel:6.3f} m/s',
        f'  Akadálytáv.:   {obs_str}',
        f'  Késleltetés:   {lat_ms:6.4f} ms  (avg: {avg_lat:.4f} ms, max: {max_lat:.4f} ms)',
        f'  Állapotváltás: {transitions}',
    ]
    return '\n'.join(lines)


def run_live_sim(
    scenario: str = 'obstacle',
    speed: float = 1.0,
    max_frames: int = 0,
    clear_screen: bool = True,
) -> None:
    """Run standalone live simulation using core_logic."""
    ctrl_cfg = AGVConfig()
    if scenario == 'normal':
        sim_cfg = AGVSimulatorConfig(random_seed=42)
        duration_s = 16.0
        op_schedule: Dict[float, str] = {}
    elif scenario == 'fault':
        sim_cfg = AGVSimulatorConfig(
            fault_inject_after_s=3.0,
            fault_clear_after_s=4.5,
            fault_target='obstacle',
            random_seed=42,
        )
        duration_s = 9.0
        op_schedule = {6.0: 'RESET_FAULT'}
    elif scenario == 'operator':
        sim_cfg = AGVSimulatorConfig(
            fault_inject_after_s=5.0,
            fault_clear_after_s=6.0,
            fault_target='obstacle',
            random_seed=42,
        )
        duration_s = 18.0
        op_schedule = {2.0: 'PAUSE', 3.5: 'RESUME', 7.0: 'RESET_FAULT'}
    else:
        sim_cfg = AGVSimulatorConfig(
            obstacle_position_m=4.6,
            obstacle_appear_s=2.5,
            obstacle_clear_s=10.5,
            random_seed=42,
        )
        duration_s = 22.0
        op_schedule = {}

    sim = AGVSimulatorCore(sim_cfg)
    ctrl = AGVControllerCore(ctrl_cfg)
    sup = CellSupervisorCore()

    last_odom = None
    last_odom_t = None
    last_obs = None
    last_obs_t = None

    total_steps = int(round(duration_s / sim_cfg.dt_s))
    if max_frames > 0:
        total_steps = min(total_steps, max_frames)

    for _ in range(total_steps):
        t0_ns = time.perf_counter_ns()
        step_out = sim.step()

        if step_out.odom_position_m is not None:
            last_odom = step_out.odom_position_m
            last_odom_t = step_out.sim_time_s
        if step_out.obstacle_distance_m is not None:
            last_obs = step_out.obstacle_distance_m
            last_obs_t = step_out.sim_time_s

        op_cmd = op_schedule.get(round(step_out.sim_time_s, 2))
        decision = ctrl.step(
            snapshot=SensorSnapshot(
                now_s=step_out.sim_time_s,
                position_m=last_odom,
                odom_stamp_s=last_odom_t,
                obstacle_distance_m=last_obs,
                obstacle_stamp_s=last_obs_t,
            ),
            sensor_timestamp_ns=t0_ns,
            decision_timestamp_ns=time.perf_counter_ns(),
            operator_command=op_cmd,
        )
        sim.set_command(decision.cmd_vel_mps, now_s=step_out.sim_time_s)
        telemetry = sup.process_decision(
            decision_payload=decision.to_dict(),
            received_time_ns=time.perf_counter_ns(),
            timestamp_s=step_out.sim_time_s,
        )

        frame = render_frame(telemetry.to_dict())
        if clear_screen:
            sys.stdout.write(ANSI_CLEAR + frame + '\n')
        else:
            sys.stdout.write(frame + '\n\n')
        sys.stdout.flush()

        if speed > 0.0:
            time.sleep(sim_cfg.dt_s / speed)


def run_replay(
    csv_path: Path,
    speed: float = 2.0,
    max_frames: int = 0,
    clear_screen: bool = True,
) -> None:
    """Replay a campaign CSV file in the terminal dashboard."""
    with csv_path.open('r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))

    if max_frames > 0:
        rows = rows[:max_frames]

    for row in rows:
        payload = {
            'timestamp_s': float(row['time_s']),
            'current_state': row['state'],
            'position_m': float(row['true_position_m']),
            'target_station_m': float(row['target_station_m']),
            'cmd_vel_mps': float(row['cmd_vel_mps']),
            'obstacle_distance_m': (
                float(row['obstacle_distance_m'])
                if row['obstacle_distance_m']
                else 99.0
            ),
            'latency_ms': float(row['latency_ms']),
            'avg_latency_ms': float(row['avg_latency_ms']),
            'max_latency_ms': float(row['max_latency_ms']),
            'state_transitions': int(row['state_transitions']),
            'reason': row['reason'],
        }
        frame = render_frame(payload)
        if clear_screen:
            sys.stdout.write(ANSI_CLEAR + frame + '\n')
        else:
            sys.stdout.write(frame + '\n\n')
        sys.stdout.flush()
        if speed > 0.0:
            time.sleep(0.05 / speed)


def run_ros_dashboard(clear_screen: bool = True) -> None:
    """Subscribe to /agv/cell_telemetry in ROS 2 and render live frames."""
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class LiveDashboardNode(Node):
        def __init__(self) -> None:
            super().__init__('live_dashboard')
            self.sub = self.create_subscription(
                String, '/agv/cell_telemetry', self.telemetry_callback, 10
            )
            self.get_logger().info(
                'Live dashboard listening on /agv/cell_telemetry'
            )

        def telemetry_callback(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            frame = render_frame(payload)
            if clear_screen:
                sys.stdout.write(ANSI_CLEAR + frame + '\n')
            else:
                sys.stdout.write(frame + '\n\n')
            sys.stdout.flush()

    rclpy.init()
    node = LiveDashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None) -> None:
    """CLI entry point for the live_dashboard executable."""
    parser = argparse.ArgumentParser(
        description='Live ANSI terminal dashboard for san_de9_ipar4.'
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        '--ros',
        action='store_true',
        help='Subscribe to ROS 2 /agv/cell_telemetry topic.',
    )
    mode.add_argument(
        '--live-sim',
        choices=('normal', 'obstacle', 'fault', 'operator'),
        help='Run standalone core_logic simulation live in terminal.',
    )
    mode.add_argument(
        '--replay',
        type=Path,
        help='Replay a recorded campaign CSV file.',
    )
    parser.add_argument(
        '--speed',
        type=float,
        default=1.0,
        help='Playback speed multiplier (0 = no sleep).',
    )
    parser.add_argument(
        '--max-frames',
        type=int,
        default=0,
        help='Stop after N frames (0 = unlimited).',
    )
    parser.add_argument(
        '--no-clear',
        action='store_true',
        help='Do not clear terminal between frames.',
    )
    args = parser.parse_args(argv)

    clear = not args.no_clear
    if args.replay is not None:
        run_replay(
            args.replay,
            speed=args.speed,
            max_frames=args.max_frames,
            clear_screen=clear,
        )
    elif args.live_sim is not None:
        run_live_sim(
            scenario=args.live_sim,
            speed=args.speed,
            max_frames=args.max_frames,
            clear_screen=clear,
        )
    else:
        run_ros_dashboard(clear_screen=clear)


if __name__ == '__main__':
    main()
