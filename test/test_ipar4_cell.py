"""Deterministic unit and scenario tests for the san_de9_ipar4 AGV cell."""

import json
import time
from typing import Dict, Optional

from san_de9_ipar4.core_logic import (
    AGVConfig,
    AGVControllerCore,
    AGVSimulatorConfig,
    AGVSimulatorCore,
    AGVState,
    CellSupervisorCore,
    SensorSnapshot,
)


def _run_closed_loop(
    sim_cfg: AGVSimulatorConfig,
    ctrl_cfg: AGVConfig,
    max_time_s: float = 25.0,
    operator_schedule: Optional[Dict[float, str]] = None,
):
    """Run a deterministic closed-loop simulation of the 3-node cell logic."""
    sim = AGVSimulatorCore(sim_cfg)
    ctrl = AGVControllerCore(ctrl_cfg)
    sup = CellSupervisorCore()

    last_odom = None
    last_odom_t = None
    last_obs = None
    last_obs_t = None

    schedule = operator_schedule or {}
    history = []
    steps = int(round(max_time_s / sim_cfg.dt_s))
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

        payload = json.loads(json.dumps(decision.to_dict()))
        telemetry = sup.process_decision(
            decision_payload=payload,
            received_time_ns=time.perf_counter_ns(),
            timestamp_s=step_out.sim_time_s,
        )
        history.append((step_out, decision, telemetry))

    return ctrl, sup, history


def test_1_normal_multi_station_mission():
    """1) AGV visits all stations [2.5, 5.5, 8.0] m cleanly."""
    ctrl_cfg = AGVConfig(stations=(2.5, 5.5, 8.0))
    sim_cfg = AGVSimulatorConfig(
        dt_s=0.05,
        odom_noise_std=0.008,
        obstacle_noise_std=0.015,
        random_seed=42,
    )

    ctrl, sup, history = _run_closed_loop(sim_cfg, ctrl_cfg, max_time_s=18.0)

    states = [dec.state for _, dec, _ in history]
    assert AGVState.NAVIGATING in states
    assert states[-1] == AGVState.MISSION_COMPLETE
    assert AGVState.SAFETY_FAULT not in states
    assert AGVState.OBSTACLE_HOLD not in states
    assert ctrl.completed_stations == [2.5, 5.5, 8.0]
    assert abs(history[-1][0].true_position_m - 8.0) <= 0.10
    assert history[-1][1].cmd_vel_mps == 0.0
    assert sup.safety_fault_count == 0


def test_2_obstacle_slowdown_hold_and_resume():
    """2) Two-zone obstacle protection slows down, holds, then resumes cleanly."""
    ctrl_cfg = AGVConfig(
        stations=(2.5, 5.5, 8.0),
        slowdown_zone_m=1.60,
        stop_zone_m=0.75,
        hysteresis_m=0.09,
        slowdown_speed=0.35,
    )
    sim_cfg = AGVSimulatorConfig(
        dt_s=0.05,
        odom_noise_std=0.008,
        obstacle_noise_std=0.015,
        obstacle_position_m=4.6,
        obstacle_appear_s=2.5,
        obstacle_clear_s=10.5,
        random_seed=42,
    )

    ctrl, sup, history = _run_closed_loop(sim_cfg, ctrl_cfg, max_time_s=24.0)

    states = [dec.state for _, dec, _ in history]
    assert AGVState.AVOIDING_SLOWDOWN in states
    assert AGVState.OBSTACLE_HOLD in states
    assert states[-1] == AGVState.MISSION_COMPLETE
    assert AGVState.SAFETY_FAULT not in states
    assert ctrl.completed_stations == [2.5, 5.5, 8.0]
    assert sup.obstacle_hold_count == 1  # No chattering thanks to hysteresis

    for _, dec, _ in history:
        if dec.state == AGVState.AVOIDING_SLOWDOWN:
            assert 0.0 <= dec.cmd_vel_mps <= ctrl_cfg.slowdown_speed + 1e-9
        if dec.state == AGVState.OBSTACLE_HOLD:
            assert dec.cmd_vel_mps == 0.0

    min_clearance = min(
        sim_cfg.obstacle_position_m - step_out.true_position_m
        for step_out, _, _ in history
        if step_out.obstacle_present
    )
    assert min_clearance > 0.65


def test_3_sensor_dropout_watchdog_safety_fault():
    """3) Sensor dropout > 0.35 s immediately latches SAFETY_FAULT at 0.0 m/s."""
    ctrl_cfg = AGVConfig(watchdog_timeout_s=0.35)
    sim_cfg = AGVSimulatorConfig(
        dt_s=0.05,
        odom_noise_std=0.008,
        obstacle_noise_std=0.015,
        fault_inject_after_s=3.0,
        fault_target='obstacle',
        random_seed=42,
    )

    ctrl, sup, history = _run_closed_loop(sim_cfg, ctrl_cfg, max_time_s=8.0)

    fault_steps = [
        (step_out.sim_time_s, dec)
        for step_out, dec, _ in history
        if dec.state == AGVState.SAFETY_FAULT
    ]
    assert fault_steps
    first_fault_time, first_fault_dec = fault_steps[0]
    assert 3.30 <= first_fault_time <= 3.45
    assert first_fault_dec.cmd_vel_mps == 0.0
    assert 'watchdog_timeout' in first_fault_dec.reason

    for _, dec, _ in history:
        if dec.timestamp_s >= first_fault_time:
            assert dec.state == AGVState.SAFETY_FAULT
            assert dec.cmd_vel_mps == 0.0

    assert ctrl.fault_latched is True
    assert sup.safety_fault_count == 1


def test_4_safety_fault_remains_latched_when_sensors_recover():
    """4) SAFETY_FAULT stays fail-closed after sensors return without RESET_FAULT."""
    ctrl_cfg = AGVConfig(watchdog_timeout_s=0.35)
    sim_cfg = AGVSimulatorConfig(
        dt_s=0.05,
        fault_inject_after_s=2.0,
        fault_clear_after_s=3.5,
        fault_target='obstacle',
        random_seed=42,
    )

    ctrl, _, history = _run_closed_loop(sim_cfg, ctrl_cfg, max_time_s=7.0)

    # Sensors are healthy again after t = 3.5 s, yet controller must remain latched.
    after_recovery = [
        dec for _, dec, _ in history if dec.timestamp_s >= 4.0
    ]
    assert after_recovery
    for dec in after_recovery:
        assert dec.obstacle_age_s <= ctrl_cfg.watchdog_timeout_s
        assert dec.state == AGVState.SAFETY_FAULT
        assert dec.cmd_vel_mps == 0.0
        assert dec.fault_latched is True
    assert ctrl.fault_latched is True


def test_5_operator_reset_fault_requires_fresh_sensors():
    """5) RESET_FAULT is rejected while sensors are stale, accepted once fresh."""
    ctrl_cfg = AGVConfig(watchdog_timeout_s=0.35)
    sim_cfg = AGVSimulatorConfig(
        dt_s=0.05,
        fault_inject_after_s=2.0,
        fault_clear_after_s=4.0,
        fault_target='obstacle',
        random_seed=42,
    )
    # Try RESET_FAULT at t=3.0 (while fault active -> must reject),
    # then again at t=5.0 (after recovery -> must accept and resume).
    schedule = {
        3.0: 'RESET_FAULT',
        5.0: 'RESET_FAULT',
    }

    ctrl, _, history = _run_closed_loop(
        sim_cfg, ctrl_cfg, max_time_s=18.0, operator_schedule=schedule
    )

    at_3s = [dec for _, dec, _ in history if abs(dec.timestamp_s - 3.0) < 1e-6][0]
    assert at_3s.state == AGVState.SAFETY_FAULT
    assert at_3s.cmd_vel_mps == 0.0
    assert at_3s.reason == 'operator_fault_reset_rejected_stale_sensors'

    at_45s = [dec for _, dec, _ in history if abs(dec.timestamp_s - 4.5) < 1e-6][0]
    assert at_45s.state == AGVState.SAFETY_FAULT  # Still latched before 5.0 s

    at_5s = [dec for _, dec, _ in history if abs(dec.timestamp_s - 5.0) < 1e-6][0]
    assert at_5s.state == AGVState.NAVIGATING
    assert at_5s.fault_latched is False
    assert at_5s.cmd_vel_mps > 0.0

    assert history[-1][1].state == AGVState.MISSION_COMPLETE
    assert ctrl.completed_stations == [2.5, 5.5, 8.0]


def test_6_operator_pause_and_resume():
    """6) Operator PAUSE halts AGV in OPERATOR_PAUSED; RESUME continues mission."""
    ctrl_cfg = AGVConfig(stations=(2.5, 5.5, 8.0))
    sim_cfg = AGVSimulatorConfig(dt_s=0.05, random_seed=42)
    schedule = {
        2.0: 'PAUSE',
        4.0: 'RESUME',
    }

    ctrl, sup, history = _run_closed_loop(
        sim_cfg, ctrl_cfg, max_time_s=18.0, operator_schedule=schedule
    )

    paused_steps = [
        dec for _, dec, _ in history if 2.0 <= dec.timestamp_s < 4.0
    ]
    assert paused_steps
    for dec in paused_steps:
        assert dec.state == AGVState.OPERATOR_PAUSED
        assert dec.cmd_vel_mps == 0.0
        assert dec.operator_paused is True

    after_resume = [
        dec for _, dec, _ in history if abs(dec.timestamp_s - 4.0) < 1e-6
    ][0]
    assert after_resume.state == AGVState.NAVIGATING
    assert after_resume.cmd_vel_mps > 0.0

    assert sup.operator_pause_count == 1
    assert history[-1][1].state == AGVState.MISSION_COMPLETE
    assert ctrl.completed_stations == [2.5, 5.5, 8.0]


def test_7_zone_boundary_noise_hysteresis_prevents_chattering():
    """7) Hysteresis prevents state chattering when obstacle distance oscillates near thresholds."""
    ctrl = AGVControllerCore(
        AGVConfig(
            slowdown_zone_m=1.60,
            stop_zone_m=0.75,
            hysteresis_m=0.09,
        )
    )

    # Oscillating readings around 1.60 m (+/- 0.04 m) and around 0.75 m (+/- 0.04 m).
    noisy_sequence = [
        2.50,  # NAVIGATING
        1.58, 1.63, 1.59, 1.65, 1.61, 1.68,  # stays AVOIDING_SLOWDOWN (exit > 1.69)
        0.74, 0.78, 0.73, 0.80, 0.76, 0.83,  # stays OBSTACLE_HOLD (exit > 0.84)
        0.90,  # exits OBSTACLE_HOLD -> AVOIDING_SLOWDOWN
        1.75,  # exits AVOIDING_SLOWDOWN -> NAVIGATING
    ]

    states = []
    for i, dist in enumerate(noisy_sequence, start=1):
        t = i * 0.05
        dec = ctrl.step(
            SensorSnapshot(
                now_s=t,
                position_m=1.0,
                odom_stamp_s=t,
                obstacle_distance_m=dist,
                obstacle_stamp_s=t,
            )
        )
        states.append(dec.state)

    # Count transitions: NAV -> SLOW -> HOLD -> SLOW -> NAV = exactly 4 transitions.
    transitions = sum(
        1 for prev, curr in zip(states, states[1:]) if prev != curr
    )
    assert transitions == 4
    assert states[0] == AGVState.NAVIGATING
    assert all(s == AGVState.AVOIDING_SLOWDOWN for s in states[1:7])
    assert all(s == AGVState.OBSTACLE_HOLD for s in states[7:13])
    assert states[13] == AGVState.AVOIDING_SLOWDOWN
    assert states[14] == AGVState.NAVIGATING


def test_8_velocity_command_invariant():
    """8) Commanded velocity satisfies 0.0 <= v <= max_speed in every step."""
    ctrl_cfg = AGVConfig(max_speed=1.0, slowdown_speed=0.35)
    scenarios = [
        (AGVSimulatorConfig(random_seed=42), {}),
        (
            AGVSimulatorConfig(
                obstacle_position_m=4.6,
                obstacle_appear_s=2.5,
                obstacle_clear_s=10.5,
                random_seed=42,
            ),
            {},
        ),
        (
            AGVSimulatorConfig(
                fault_inject_after_s=2.5,
                fault_clear_after_s=4.0,
                random_seed=42,
            ),
            {1.5: 'PAUSE', 2.0: 'RESUME', 5.0: 'RESET_FAULT'},
        ),
    ]

    for sim_cfg, sched in scenarios:
        _, _, history = _run_closed_loop(
            sim_cfg, ctrl_cfg, max_time_s=22.0, operator_schedule=sched
        )
        for _, dec, _ in history:
            assert 0.0 <= dec.cmd_vel_mps <= ctrl_cfg.max_speed + 1e-12
