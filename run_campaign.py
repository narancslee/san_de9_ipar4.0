#!/usr/bin/env python3
"""Reproducible measurement campaign runner for the san_de9_ipar4 AGV cell.

Executes four deterministic scenarios at 20 Hz:
  1) scenario_1_normal_mission
  2) scenario_2_obstacle_avoidance
  3) scenario_3_sensor_fault_injection
  4) scenario_4_operator_pause_and_fault_reset

Saves per-step time-series CSV files to results/*.csv and aggregated KPIs
to results/summary.json.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
import time
from typing import Dict, List, Optional

from san_de9_ipar4.core_logic import (
    AGVConfig,
    AGVControllerCore,
    AGVSimulatorConfig,
    AGVSimulatorCore,
    AGVState,
    CellSupervisorCore,
    SensorSnapshot,
)


RESULTS_DIR = Path(__file__).resolve().parent / 'results'


def run_scenario(
    name: str,
    sim_cfg: AGVSimulatorConfig,
    ctrl_cfg: AGVConfig,
    duration_s: float,
    operator_schedule: Optional[Dict[float, str]] = None,
) -> Dict[str, object]:
    """Execute one deterministic scenario and write its CSV log."""
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    csv_path = RESULTS_DIR / f'{name}.csv'

    sim = AGVSimulatorCore(sim_cfg)
    ctrl = AGVControllerCore(ctrl_cfg)
    sup = CellSupervisorCore()

    last_odom = None
    last_odom_t = None
    last_obs = None
    last_obs_t = None
    schedule = operator_schedule or {}

    rows: List[Dict[str, object]] = []
    first_complete_time = None
    first_slowdown_time = None
    first_hold_time = None
    first_fault_time = None
    first_pause_time = None
    min_obstacle_dist = float('inf')
    min_true_clearance = float('inf')

    steps = int(round(duration_s / sim_cfg.dt_s))
    for _ in range(steps):
        sensor_ts_ns = time.perf_counter_ns()
        step_out = sim.step()

        if step_out.odom_position_m is not None:
            last_odom = step_out.odom_position_m
            last_odom_t = step_out.sim_time_s
        if step_out.obstacle_distance_m is not None:
            last_obs = step_out.obstacle_distance_m
            last_obs_t = step_out.sim_time_s

        op_cmd = schedule.get(round(step_out.sim_time_s, 2))
        snapshot = SensorSnapshot(
            now_s=step_out.sim_time_s,
            position_m=last_odom,
            odom_stamp_s=last_odom_t,
            obstacle_distance_m=last_obs,
            obstacle_stamp_s=last_obs_t,
        )
        decision = ctrl.step(
            snapshot=snapshot,
            sensor_timestamp_ns=sensor_ts_ns,
            decision_timestamp_ns=time.perf_counter_ns(),
            operator_command=op_cmd,
        )
        sim.set_command(decision.cmd_vel_mps, now_s=step_out.sim_time_s)

        encoded = json.dumps(decision.to_dict(), sort_keys=True)
        payload = json.loads(encoded)
        telemetry = sup.process_decision(
            decision_payload=payload,
            received_time_ns=time.perf_counter_ns(),
            timestamp_s=step_out.sim_time_s,
        )

        if (
            decision.state == AGVState.MISSION_COMPLETE
            and first_complete_time is None
        ):
            first_complete_time = step_out.sim_time_s
        if (
            decision.state == AGVState.AVOIDING_SLOWDOWN
            and first_slowdown_time is None
        ):
            first_slowdown_time = step_out.sim_time_s
        if (
            decision.state == AGVState.OBSTACLE_HOLD
            and first_hold_time is None
        ):
            first_hold_time = step_out.sim_time_s
        if (
            decision.state == AGVState.SAFETY_FAULT
            and first_fault_time is None
        ):
            first_fault_time = step_out.sim_time_s
        if (
            decision.state == AGVState.OPERATOR_PAUSED
            and first_pause_time is None
        ):
            first_pause_time = step_out.sim_time_s

        if last_obs is not None:
            min_obstacle_dist = min(min_obstacle_dist, last_obs)
        if step_out.obstacle_present:
            min_true_clearance = min(
                min_true_clearance,
                sim_cfg.obstacle_position_m - step_out.true_position_m,
            )

        rows.append({
            'time_s': f'{step_out.sim_time_s:.3f}',
            'true_position_m': f'{step_out.true_position_m:.4f}',
            'odom_position_m': (
                f'{step_out.odom_position_m:.4f}'
                if step_out.odom_position_m is not None
                else ''
            ),
            'true_velocity_mps': f'{step_out.true_velocity_mps:.4f}',
            'cmd_vel_mps': f'{decision.cmd_vel_mps:.4f}',
            'obstacle_distance_m': (
                f'{step_out.obstacle_distance_m:.4f}'
                if step_out.obstacle_distance_m is not None
                else ''
            ),
            'obstacle_present': int(step_out.obstacle_present),
            'fault_active': int(step_out.fault_active),
            'operator_cmd': op_cmd or '',
            'target_station_m': f'{decision.target_station_m:.2f}',
            'station_index': decision.station_index,
            'state': decision.state.value,
            'odom_age_s': f'{decision.odom_age_s:.4f}',
            'obstacle_age_s': f'{decision.obstacle_age_s:.4f}',
            'reason': decision.reason,
            'latency_ms': f'{telemetry.latency_ms:.4f}',
            'avg_latency_ms': f'{telemetry.avg_latency_ms:.4f}',
            'max_latency_ms': f'{telemetry.max_latency_ms:.4f}',
            'state_transitions': telemetry.state_transitions,
        })

    fieldnames = list(rows[0].keys())
    with csv_path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    sorted_lat = sorted(sup.latencies_ms)
    p95_idx = min(len(sorted_lat) - 1, int(0.95 * len(sorted_lat)))
    p95_latency_ms = sorted_lat[p95_idx] if sorted_lat else 0.0

    last_row = rows[-1]
    return {
        'scenario': name,
        'csv_file': f'results/{name}.csv',
        'duration_s': duration_s,
        'sample_rate_hz': round(1.0 / sim_cfg.dt_s, 1),
        'samples': len(rows),
        'final_state': last_row['state'],
        'final_position_m': round(float(last_row['true_position_m']), 4),
        'completed_stations_m': ctrl.completed_stations,
        'state_transitions': sup.state_transitions,
        'safety_fault_count': sup.safety_fault_count,
        'obstacle_hold_count': sup.obstacle_hold_count,
        'operator_pause_count': sup.operator_pause_count,
        'mission_complete_time_s': first_complete_time,
        'first_slowdown_time_s': first_slowdown_time,
        'first_hold_time_s': first_hold_time,
        'first_pause_time_s': first_pause_time,
        'first_fault_time_s': first_fault_time,
        'min_measured_obstacle_distance_m': round(min_obstacle_dist, 4),
        'min_true_obstacle_clearance_m': (
            round(min_true_clearance, 4)
            if min_true_clearance < float('inf')
            else None
        ),
        'avg_latency_ms': round(sum(sup.latencies_ms) / len(sup.latencies_ms), 4),
        'p95_latency_ms': round(p95_latency_ms, 4),
        'max_latency_ms': round(sup.max_latency_ms, 4),
        'parameters': {
            'stations_m': list(ctrl_cfg.stations),
            'odom_noise_std_m': sim_cfg.odom_noise_std,
            'obstacle_noise_std_m': sim_cfg.obstacle_noise_std,
            'slowdown_zone_m': ctrl_cfg.slowdown_zone_m,
            'stop_zone_m': ctrl_cfg.stop_zone_m,
            'hysteresis_m': ctrl_cfg.hysteresis_m,
            'watchdog_timeout_s': ctrl_cfg.watchdog_timeout_s,
            'obstacle_position_m': sim_cfg.obstacle_position_m,
            'obstacle_appear_s': sim_cfg.obstacle_appear_s,
            'obstacle_clear_s': sim_cfg.obstacle_clear_s,
            'fault_inject_after_s': sim_cfg.fault_inject_after_s,
            'fault_clear_after_s': sim_cfg.fault_clear_after_s,
            'fault_target': sim_cfg.fault_target,
            'operator_schedule': {str(k): v for k, v in schedule.items()},
            'random_seed': sim_cfg.random_seed,
        },
    }


def main() -> None:
    """Run all four measurement campaign scenarios and write summary.json."""
    ctrl_cfg = AGVConfig(
        stations=(2.5, 5.5, 8.0),
        kp=0.85,
        max_speed=1.0,
        slowdown_speed=0.35,
        goal_tolerance_m=0.06,
        slowdown_zone_m=1.60,
        stop_zone_m=0.75,
        hysteresis_m=0.09,
        watchdog_timeout_s=0.35,
    )

    scenarios = [
        (
            'scenario_1_normal_mission',
            AGVSimulatorConfig(
                dt_s=0.05,
                odom_noise_std=0.008,
                obstacle_noise_std=0.015,
                random_seed=42,
            ),
            16.0,
            {},
        ),
        (
            'scenario_2_obstacle_avoidance',
            AGVSimulatorConfig(
                dt_s=0.05,
                odom_noise_std=0.008,
                obstacle_noise_std=0.015,
                obstacle_position_m=4.6,
                obstacle_appear_s=2.5,
                obstacle_clear_s=10.5,
                random_seed=42,
            ),
            24.0,
            {},
        ),
        (
            'scenario_3_sensor_fault_injection',
            AGVSimulatorConfig(
                dt_s=0.05,
                odom_noise_std=0.008,
                obstacle_noise_std=0.015,
                fault_inject_after_s=3.0,
                fault_target='obstacle',
                random_seed=42,
            ),
            8.0,
            {},
        ),
        (
            'scenario_4_operator_pause_and_fault_reset',
            AGVSimulatorConfig(
                dt_s=0.05,
                odom_noise_std=0.008,
                obstacle_noise_std=0.015,
                fault_inject_after_s=5.0,
                fault_clear_after_s=6.5,
                fault_target='obstacle',
                random_seed=42,
            ),
            22.0,
            {
                2.0: 'PAUSE',
                3.5: 'RESUME',
                6.0: 'RESET_FAULT',   # rejected (sensors still stale)
                7.5: 'RESET_FAULT',   # accepted (sensors fresh)
            },
        ),
    ]

    results = {}
    for name, sim_cfg, duration_s, schedule in scenarios:
        summary = run_scenario(name, sim_cfg, ctrl_cfg, duration_s, schedule)
        results[name] = summary
        print(
            f"[{name}] final_state={summary['final_state']} "
            f"pos={summary['final_position_m']:.3f} m "
            f"transitions={summary['state_transitions']} "
            f"holds={summary['obstacle_hold_count']} "
            f"pauses={summary['operator_pause_count']} "
            f"avg_lat={summary['avg_latency_ms']:.4f} ms "
            f"max_lat={summary['max_latency_ms']:.4f} ms"
        )

    summary_path = RESULTS_DIR / 'summary.json'
    with summary_path.open('w', encoding='utf-8') as f:
        json.dump(
            {
                'package': 'san_de9_ipar4',
                'control_rate_hz': 20.0,
                'scenarios': results,
            },
            f,
            indent=2,
            ensure_ascii=False,
        )
    print(f'Summary written to {summary_path}')


if __name__ == '__main__':
    main()
