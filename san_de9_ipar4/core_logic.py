"""ROS-independent core logic for the Industry 4.0 AGV intralogistics cell.

Implements:
- Multi-station 1D intralogistics waypoint tracking ([2.5, 5.5, 8.0] m).
- Two-zone obstacle safety protection with hysteresis (slowdown <= 1.60 m,
  emergency hold <= 0.75 m, hysteresis band 0.09 m).
- Fail-closed sensor freshness watchdog (odom or obstacle age > 0.35 s ->
  0.0 m/s and latched SAFETY_FAULT).
- Active human CPS operator commands (PAUSE, RESUME, RESET_FAULT).
- Discrete finite state machine (IDLE, NAVIGATING, AVOIDING_SLOWDOWN,
  OBSTACLE_HOLD, OPERATOR_PAUSED, SAFETY_FAULT, MISSION_COMPLETE).
- Reusable deterministic plant simulator and cell telemetry supervisor cores.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import random
from typing import Dict, List, Optional, Tuple


class AGVState(str, Enum):
    """Discrete operating states of the intralogistics AGV cell."""

    IDLE = 'IDLE'
    NAVIGATING = 'NAVIGATING'
    AVOIDING_SLOWDOWN = 'AVOIDING_SLOWDOWN'
    OBSTACLE_HOLD = 'OBSTACLE_HOLD'
    OPERATOR_PAUSED = 'OPERATOR_PAUSED'
    SAFETY_FAULT = 'SAFETY_FAULT'
    MISSION_COMPLETE = 'MISSION_COMPLETE'


@dataclass(frozen=True)
class AGVConfig:
    """Control, safety, hysteresis, and mission parameters for the AGV."""

    stations: Tuple[float, ...] = (2.5, 5.5, 8.0)
    kp: float = 0.85
    max_speed: float = 1.0
    slowdown_speed: float = 0.35
    goal_tolerance_m: float = 0.06
    slowdown_zone_m: float = 1.60
    stop_zone_m: float = 0.75
    hysteresis_m: float = 0.09
    watchdog_timeout_s: float = 0.35

    def __post_init__(self) -> None:
        if not self.stations:
            raise ValueError('At least one target station must be configured.')
        if self.stop_zone_m <= 0.0 or self.slowdown_zone_m <= self.stop_zone_m:
            raise ValueError(
                'Safety zones must satisfy 0 < stop_zone_m < slowdown_zone_m.'
            )
        if self.hysteresis_m < 0.0:
            raise ValueError('hysteresis_m must be non-negative.')
        if self.watchdog_timeout_s <= 0.0:
            raise ValueError('watchdog_timeout_s must be positive.')


@dataclass(frozen=True)
class SensorSnapshot:
    """Latest sensor observations and timestamps delivered to the controller."""

    now_s: float
    position_m: Optional[float]
    odom_stamp_s: Optional[float]
    obstacle_distance_m: Optional[float]
    obstacle_stamp_s: Optional[float]


@dataclass(frozen=True)
class ControlDecision:
    """Deterministic control decision emitted at each control cycle."""

    timestamp_s: float
    state: AGVState
    cmd_vel_mps: float
    position_m: float
    target_station_m: float
    station_index: int
    total_stations: int
    obstacle_distance_m: float
    odom_age_s: float
    obstacle_age_s: float
    reason: str
    operator_paused: bool = False
    fault_latched: bool = False
    sensor_timestamp_ns: int = 0
    decision_timestamp_ns: int = 0

    def to_dict(self) -> Dict[str, object]:
        """Serialize the control decision to a JSON-compatible dictionary."""
        return {
            'timestamp_s': round(self.timestamp_s, 6),
            'state': self.state.value,
            'cmd_vel_mps': round(self.cmd_vel_mps, 6),
            'position_m': round(self.position_m, 6),
            'target_station_m': round(self.target_station_m, 6),
            'station_index': self.station_index,
            'total_stations': self.total_stations,
            'obstacle_distance_m': (
                round(self.obstacle_distance_m, 6)
                if math.isfinite(self.obstacle_distance_m)
                else 99.0
            ),
            'odom_age_s': (
                round(self.odom_age_s, 6)
                if math.isfinite(self.odom_age_s)
                else -1.0
            ),
            'obstacle_age_s': (
                round(self.obstacle_age_s, 6)
                if math.isfinite(self.obstacle_age_s)
                else -1.0
            ),
            'reason': self.reason,
            'operator_paused': self.operator_paused,
            'fault_latched': self.fault_latched,
            'sensor_timestamp_ns': self.sensor_timestamp_ns,
            'decision_timestamp_ns': self.decision_timestamp_ns,
        }


class AGVControllerCore:
    """Pure-Python deterministic controller, safety FSM, and operator gate."""

    VALID_OPERATOR_COMMANDS = ('PAUSE', 'RESUME', 'RESET_FAULT')

    def __init__(self, config: Optional[AGVConfig] = None) -> None:
        self.config = config or AGVConfig()
        self.state: AGVState = AGVState.IDLE
        self.station_index: int = 0
        self.completed_stations: List[float] = []
        self.mission_active: bool = True
        self.fault_latched: bool = False
        self.operator_paused: bool = False
        self._has_received_sensors: bool = False
        self._in_stop_zone: bool = False
        self._in_slowdown_zone: bool = False
        self._pending_operator_cmds: List[str] = []

    @property
    def current_target(self) -> float:
        """Return the active target station position in meters."""
        idx = min(self.station_index, len(self.config.stations) - 1)
        return self.config.stations[idx]

    def reset(self) -> None:
        """Reset controller state and unlatch safety faults."""
        self.state = AGVState.IDLE
        self.station_index = 0
        self.completed_stations.clear()
        self.mission_active = True
        self.fault_latched = False
        self.operator_paused = False
        self._has_received_sensors = False
        self._in_stop_zone = False
        self._in_slowdown_zone = False
        self._pending_operator_cmds.clear()

    def queue_operator_command(self, raw_command: str) -> bool:
        """Queue an operator command (PAUSE, RESUME, RESET_FAULT)."""
        cmd = raw_command.strip().upper()
        if cmd not in self.VALID_OPERATOR_COMMANDS:
            return False
        self._pending_operator_cmds.append(cmd)
        return True

    def _process_operator_commands(
        self,
        sensors_fresh: bool,
        extra_command: Optional[str] = None,
    ) -> Optional[str]:
        """Process queued operator commands and return notable status reason."""
        commands = list(self._pending_operator_cmds)
        self._pending_operator_cmds.clear()
        if extra_command is not None:
            cmd_norm = extra_command.strip().upper()
            if cmd_norm in self.VALID_OPERATOR_COMMANDS:
                commands.append(cmd_norm)

        note: Optional[str] = None
        for cmd in commands:
            if cmd == 'PAUSE':
                self.operator_paused = True
                note = 'operator_pause_requested'
            elif cmd == 'RESUME':
                self.operator_paused = False
                note = 'operator_resume_requested'
            elif cmd == 'RESET_FAULT':
                if self.fault_latched:
                    if sensors_fresh:
                        self.fault_latched = False
                        self._in_stop_zone = False
                        self._in_slowdown_zone = False
                        note = 'operator_fault_reset_accepted'
                    else:
                        note = 'operator_fault_reset_rejected_stale_sensors'
                else:
                    note = 'operator_fault_reset_no_active_fault'
        return note

    def _update_safety_zones(self, obs_dist: float) -> Tuple[bool, bool]:
        """Apply hysteresis to stop and slowdown zones to prevent chattering."""
        h = self.config.hysteresis_m

        if self._in_stop_zone:
            if obs_dist > (self.config.stop_zone_m + h):
                self._in_stop_zone = False
        else:
            if obs_dist <= self.config.stop_zone_m:
                self._in_stop_zone = True

        if self._in_slowdown_zone:
            if obs_dist > (self.config.slowdown_zone_m + h):
                self._in_slowdown_zone = False
        else:
            if obs_dist <= self.config.slowdown_zone_m:
                self._in_slowdown_zone = True

        return self._in_stop_zone, self._in_slowdown_zone

    def step(
        self,
        snapshot: SensorSnapshot,
        sensor_timestamp_ns: int = 0,
        decision_timestamp_ns: int = 0,
        operator_command: Optional[str] = None,
    ) -> ControlDecision:
        """Evaluate one control cycle and return the resulting decision."""
        now_s = snapshot.now_s
        total_stations = len(self.config.stations)

        odom_age = (
            max(0.0, now_s - snapshot.odom_stamp_s)
            if snapshot.odom_stamp_s is not None
            else math.inf
        )
        obstacle_age = (
            max(0.0, now_s - snapshot.obstacle_stamp_s)
            if snapshot.obstacle_stamp_s is not None
            else math.inf
        )

        pos = snapshot.position_m if snapshot.position_m is not None else 0.0
        obs_dist = (
            snapshot.obstacle_distance_m
            if snapshot.obstacle_distance_m is not None
            else math.inf
        )

        sensors_fresh = (
            odom_age <= self.config.watchdog_timeout_s
            and obstacle_age <= self.config.watchdog_timeout_s
        )

        # Wait in IDLE until both sensor streams have delivered at least once.
        if not self._has_received_sensors:
            if (
                snapshot.position_m is not None
                and snapshot.odom_stamp_s is not None
                and snapshot.obstacle_distance_m is not None
                and snapshot.obstacle_stamp_s is not None
            ):
                self._has_received_sensors = True
            else:
                self._process_operator_commands(
                    sensors_fresh=False, extra_command=operator_command
                )
                self.state = AGVState.IDLE
                return ControlDecision(
                    timestamp_s=now_s,
                    state=self.state,
                    cmd_vel_mps=0.0,
                    position_m=pos,
                    target_station_m=self.current_target,
                    station_index=self.station_index,
                    total_stations=total_stations,
                    obstacle_distance_m=obs_dist,
                    odom_age_s=odom_age,
                    obstacle_age_s=obstacle_age,
                    reason='waiting_for_initial_sensors',
                    operator_paused=self.operator_paused,
                    fault_latched=self.fault_latched,
                    sensor_timestamp_ns=sensor_timestamp_ns,
                    decision_timestamp_ns=decision_timestamp_ns,
                )

        # Process operator commands (PAUSE / RESUME / RESET_FAULT).
        op_note = self._process_operator_commands(
            sensors_fresh=sensors_fresh,
            extra_command=operator_command,
        )

        # Priority 1: Sensor freshness watchdog (> 0.35 s -> latch SAFETY_FAULT).
        if not sensors_fresh:
            self.fault_latched = True
            self.state = AGVState.SAFETY_FAULT
            if op_note == 'operator_fault_reset_rejected_stale_sensors':
                reason = op_note
            elif (
                odom_age > self.config.watchdog_timeout_s
                and obstacle_age > self.config.watchdog_timeout_s
            ):
                reason = 'watchdog_timeout_odom_and_obstacle'
            elif odom_age > self.config.watchdog_timeout_s:
                reason = 'watchdog_timeout_odom'
            else:
                reason = 'watchdog_timeout_obstacle'
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason=reason,
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Fail-closed latch: stays in SAFETY_FAULT even after sensors recover
        # until an operator RESET_FAULT command is accepted.
        if self.fault_latched:
            self.state = AGVState.SAFETY_FAULT
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='safety_fault_latched_awaiting_reset',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Already finished mission: hold zero velocity.
        if self.state == AGVState.MISSION_COMPLETE or not self.mission_active:
            self.state = AGVState.MISSION_COMPLETE
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='mission_complete',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Priority 2: Active operator PAUSE override.
        if self.operator_paused:
            self.state = AGVState.OPERATOR_PAUSED
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='operator_paused',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Check station arrival and advance through the multi-station route.
        while (
            self.station_index < total_stations
            and abs(self.config.stations[self.station_index] - pos)
            <= self.config.goal_tolerance_m
        ):
            self.completed_stations.append(
                self.config.stations[self.station_index]
            )
            self.station_index += 1

        if self.station_index >= total_stations:
            self.mission_active = False
            self.state = AGVState.MISSION_COMPLETE
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.config.stations[-1],
                station_index=total_stations,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='all_stations_reached',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Update hysteresis-protected two-zone obstacle flags.
        in_stop_zone, in_slowdown_zone = self._update_safety_zones(obs_dist)

        # Priority 3: Emergency obstacle hold zone (<= 0.75 m, exit > 0.84 m).
        if in_stop_zone:
            self.state = AGVState.OBSTACLE_HOLD
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=0.0,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='obstacle_in_stop_zone',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Compute forward-only proportional velocity (invariant: 0.0 <= v <= max_speed).
        error = max(0.0, self.current_target - pos)
        nominal_vel = min(self.config.max_speed, self.config.kp * error)

        # Priority 4: Obstacle slowdown zone (<= 1.60 m, exit > 1.69 m).
        if in_slowdown_zone:
            self.state = AGVState.AVOIDING_SLOWDOWN
            limited_vel = min(self.config.slowdown_speed, nominal_vel)
            return ControlDecision(
                timestamp_s=now_s,
                state=self.state,
                cmd_vel_mps=limited_vel,
                position_m=pos,
                target_station_m=self.current_target,
                station_index=self.station_index,
                total_stations=total_stations,
                obstacle_distance_m=obs_dist,
                odom_age_s=odom_age,
                obstacle_age_s=obstacle_age,
                reason='obstacle_in_slowdown_zone',
                operator_paused=self.operator_paused,
                fault_latched=self.fault_latched,
                sensor_timestamp_ns=sensor_timestamp_ns,
                decision_timestamp_ns=decision_timestamp_ns,
            )

        # Nominal navigation.
        self.state = AGVState.NAVIGATING
        reason = (
            op_note
            if op_note in ('operator_fault_reset_accepted', 'operator_resume_requested')
            else 'tracking_station'
        )
        return ControlDecision(
            timestamp_s=now_s,
            state=self.state,
            cmd_vel_mps=nominal_vel,
            position_m=pos,
            target_station_m=self.current_target,
            station_index=self.station_index,
            total_stations=total_stations,
            obstacle_distance_m=obs_dist,
            odom_age_s=odom_age,
            obstacle_age_s=obstacle_age,
            reason=reason,
            operator_paused=self.operator_paused,
            fault_latched=self.fault_latched,
            sensor_timestamp_ns=sensor_timestamp_ns,
            decision_timestamp_ns=decision_timestamp_ns,
        )


@dataclass(frozen=True)
class AGVSimulatorConfig:
    """Configuration for the 20 Hz AGV kinematics and sensor simulator."""

    dt_s: float = 0.05
    odom_noise_std: float = 0.008
    obstacle_noise_std: float = 0.015
    command_timeout_s: float = 0.50
    max_range_m: float = 10.0
    obstacle_position_m: float = 4.6
    obstacle_appear_s: float = -1.0
    obstacle_clear_s: float = -1.0
    fault_inject_after_s: float = -1.0
    fault_clear_after_s: float = -1.0
    fault_target: str = 'obstacle'  # 'odom', 'obstacle', or 'both'
    random_seed: int = 42


@dataclass(frozen=True)
class SimulatorStepOutput:
    """Outputs generated by one 20 Hz simulator step."""

    sim_time_s: float
    true_position_m: float
    true_velocity_mps: float
    odom_position_m: Optional[float]
    obstacle_distance_m: Optional[float]
    obstacle_present: bool
    fault_active: bool


class AGVSimulatorCore:
    """Pure-Python 1D AGV plant with Gaussian sensor noise and fault injection."""

    def __init__(self, config: Optional[AGVSimulatorConfig] = None) -> None:
        self.config = config or AGVSimulatorConfig()
        self.rng = random.Random(self.config.random_seed)
        self.sim_time_s: float = 0.0
        self.position_m: float = 0.0
        self.velocity_mps: float = 0.0
        self.last_cmd_time_s: float = 0.0

    def set_command(self, velocity_mps: float, now_s: Optional[float] = None) -> None:
        """Apply a new velocity command from the controller."""
        self.velocity_mps = float(velocity_mps)
        self.last_cmd_time_s = self.sim_time_s if now_s is None else now_s

    def _is_obstacle_present(self, t_s: float) -> bool:
        if self.config.obstacle_appear_s < 0.0:
            return False
        if t_s < self.config.obstacle_appear_s:
            return False
        if (
            self.config.obstacle_clear_s > self.config.obstacle_appear_s
            and t_s >= self.config.obstacle_clear_s
        ):
            return False
        return True

    def _is_fault_active(self, t_s: float) -> bool:
        if self.config.fault_inject_after_s < 0.0:
            return False
        if t_s < self.config.fault_inject_after_s:
            return False
        if (
            self.config.fault_clear_after_s > self.config.fault_inject_after_s
            and t_s >= self.config.fault_clear_after_s
        ):
            return False
        return True

    def step(self) -> SimulatorStepOutput:
        """Advance kinematics by dt_s and produce noisy sensor readings."""
        self.sim_time_s = round(self.sim_time_s + self.config.dt_s, 9)

        if (self.sim_time_s - self.last_cmd_time_s) > self.config.command_timeout_s:
            self.velocity_mps = 0.0

        self.position_m += self.velocity_mps * self.config.dt_s

        fault_active = self._is_fault_active(self.sim_time_s)
        publish_odom = not (
            fault_active and self.config.fault_target in ('odom', 'both')
        )
        publish_obstacle = not (
            fault_active and self.config.fault_target in ('obstacle', 'both')
        )

        odom_reading: Optional[float] = None
        if publish_odom:
            noise = (
                self.rng.gauss(0.0, self.config.odom_noise_std)
                if self.config.odom_noise_std > 0.0
                else 0.0
            )
            odom_reading = self.position_m + noise

        obstacle_present = self._is_obstacle_present(self.sim_time_s)
        obstacle_reading: Optional[float] = None
        if publish_obstacle:
            if obstacle_present and self.config.obstacle_position_m >= self.position_m:
                true_dist = max(0.05, self.config.obstacle_position_m - self.position_m)
                true_dist = min(self.config.max_range_m, true_dist)
            else:
                true_dist = self.config.max_range_m
            obs_noise = (
                self.rng.gauss(0.0, self.config.obstacle_noise_std)
                if self.config.obstacle_noise_std > 0.0
                else 0.0
            )
            obstacle_reading = max(0.02, true_dist + obs_noise)

        return SimulatorStepOutput(
            sim_time_s=self.sim_time_s,
            true_position_m=self.position_m,
            true_velocity_mps=self.velocity_mps,
            odom_position_m=odom_reading,
            obstacle_distance_m=obstacle_reading,
            obstacle_present=obstacle_present,
            fault_active=fault_active,
        )


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Aggregated cell-level supervisory telemetry."""

    timestamp_s: float
    current_state: str
    state_transitions: int
    messages_processed: int
    latency_ms: float
    avg_latency_ms: float
    max_latency_ms: float
    safety_fault_count: int
    obstacle_hold_count: int
    operator_pause_count: int
    station_index: int
    total_stations: int
    position_m: float = 0.0
    target_station_m: float = 0.0
    cmd_vel_mps: float = 0.0
    obstacle_distance_m: float = 99.0
    reason: str = ''

    def to_dict(self) -> Dict[str, object]:
        """Serialize telemetry snapshot to a JSON-compatible dictionary."""
        return {
            'timestamp_s': round(self.timestamp_s, 6),
            'current_state': self.current_state,
            'state_transitions': self.state_transitions,
            'messages_processed': self.messages_processed,
            'latency_ms': round(self.latency_ms, 4),
            'avg_latency_ms': round(self.avg_latency_ms, 4),
            'max_latency_ms': round(self.max_latency_ms, 4),
            'safety_fault_count': self.safety_fault_count,
            'obstacle_hold_count': self.obstacle_hold_count,
            'operator_pause_count': self.operator_pause_count,
            'station_index': self.station_index,
            'total_stations': self.total_stations,
            'position_m': round(self.position_m, 4),
            'target_station_m': round(self.target_station_m, 2),
            'cmd_vel_mps': round(self.cmd_vel_mps, 4),
            'obstacle_distance_m': round(self.obstacle_distance_m, 4),
            'reason': self.reason,
        }


class CellSupervisorCore:
    """Computes end-to-end latency statistics and state transition counters."""

    def __init__(self) -> None:
        self.last_state: Optional[str] = None
        self.state_transitions: int = 0
        self.messages_processed: int = 0
        self._latency_sum_ms: float = 0.0
        self.max_latency_ms: float = 0.0
        self.safety_fault_count: int = 0
        self.obstacle_hold_count: int = 0
        self.operator_pause_count: int = 0
        self.latencies_ms: List[float] = []

    def process_decision(
        self,
        decision_payload: Dict[str, object],
        received_time_ns: int,
        timestamp_s: float = 0.0,
    ) -> TelemetrySnapshot:
        """Update KPIs from a control decision payload and return telemetry."""
        state = str(decision_payload.get('state', AGVState.IDLE.value))
        entered_new = self.last_state is None or state != self.last_state
        if self.last_state is not None and state != self.last_state:
            self.state_transitions += 1
        if entered_new:
            if state == AGVState.SAFETY_FAULT.value:
                self.safety_fault_count += 1
            elif state == AGVState.OBSTACLE_HOLD.value:
                self.obstacle_hold_count += 1
            elif state == AGVState.OPERATOR_PAUSED.value:
                self.operator_pause_count += 1

        self.last_state = state
        self.messages_processed += 1

        ref_ns = int(decision_payload.get('sensor_timestamp_ns') or 0)
        if ref_ns <= 0:
            ref_ns = int(decision_payload.get('decision_timestamp_ns') or 0)

        if ref_ns > 0 and received_time_ns >= ref_ns:
            latency_ms = (received_time_ns - ref_ns) / 1e6
        else:
            latency_ms = 0.0

        self._latency_sum_ms += latency_ms
        self.max_latency_ms = max(self.max_latency_ms, latency_ms)
        self.latencies_ms.append(latency_ms)
        avg_latency_ms = self._latency_sum_ms / self.messages_processed

        return TelemetrySnapshot(
            timestamp_s=timestamp_s,
            current_state=state,
            state_transitions=self.state_transitions,
            messages_processed=self.messages_processed,
            latency_ms=latency_ms,
            avg_latency_ms=avg_latency_ms,
            max_latency_ms=self.max_latency_ms,
            safety_fault_count=self.safety_fault_count,
            obstacle_hold_count=self.obstacle_hold_count,
            operator_pause_count=self.operator_pause_count,
            station_index=int(decision_payload.get('station_index', 0)),
            total_stations=int(decision_payload.get('total_stations', 0)),
            position_m=float(decision_payload.get('position_m', 0.0)),
            target_station_m=float(decision_payload.get('target_station_m', 0.0)),
            cmd_vel_mps=float(decision_payload.get('cmd_vel_mps', 0.0)),
            obstacle_distance_m=float(
                decision_payload.get('obstacle_distance_m', 99.0)
            ),
            reason=str(decision_payload.get('reason', '')),
        )
