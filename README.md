# san_de9_ipar4

Industry 4.0 cyber-physical intralogistics AGV cell implemented as a ROS 2 Humble Python package for the **Industry 4.0 Technologies (`GKNB_INTM087`)** course at Széchenyi István University.

The system boundary is intentionally scoped to a **1D rail/corridor intralogistics AGV cell** operating at 20 Hz (50 ms control cycle), focusing on multi-station tracking (`[2.5, 5.5, 8.0] m`), hysteresis-protected two-zone obstacle safety, a fail-closed sensor watchdog, active human operator control, and end-to-end supervisory telemetry. Out-of-scope concerns (2D SLAM, fleet dispatching, battery management, and ERP/MES storage) interface cleanly through the cell's JSON telemetry boundary.

- **Author:** Sánta Roland (`DE95M9`)
- **Program:** Computer Science Engineering BSc
- **License:** MIT ([LICENSE](LICENSE))

## CPS Component Classification

| CPS Layer | System Component | Role & Responsibility | Interface / Implementation |
|---|---|---|---|
| **Physical** | 1D rail/corridor AGV plant, stations (`[2.5, 5.5, 8.0] m`), dynamic aisle obstacle | Vehicle kinematics, station servicing, and physical obstacle clearance along the corridor | `agv_simulator` / `AGVSimulatorCore` (`dt = 0.05 s`) |
| **Transducer (Sensor / Actuator)** | Odometry encoder, forward range sensor, velocity drive interface | Noisy position (`σ = 0.008 m`) and obstacle distance (`σ = 0.015 m`) acquisition; velocity actuation | `/odom` (`Odometry`), `/obstacle_distance` (`Float32`), `/cmd_vel` (`Twist`) at 20 Hz |
| **Logical** | ROS-independent control core, controller node, cell supervisor, CI verification | Multi-station tracking, two-zone safety with `0.09 m` hysteresis, `0.35 s` fail-closed watchdog, 7-state FSM, latency KPIs | `core_logic.py`, `agv_controller`, `cell_supervisor`, `/agv/control_decision`, `/agv/cell_telemetry` |
| **Human** | Cell operator and commissioning engineer | Active `PAUSE`, `RESUME`, and conditional `RESET_FAULT` intervention; live telemetry monitoring | `/agv/operator_cmd` (`String`), `live_dashboard`, `run_demo.sh` |

## System Architecture

The control, safety, and telemetry logic is isolated inside `san_de9_ipar4/core_logic.py` and shared identically across the three ROS 2 Humble nodes (`agv_simulator`, `agv_controller`, `cell_supervisor`), the terminal live dashboard (`live_dashboard`), the deterministic `pytest` suite, and the campaign runner (`run_campaign.py`).

```mermaid
graph LR
    SIM["/agv_simulator<br/>(20 Hz kinematics + noise)"] -->|"/odom<br/>nav_msgs/Odometry"| CTRL["/agv_controller<br/>(core_logic + watchdog)"]
    SIM -->|"/obstacle_distance<br/>std_msgs/Float32"| CTRL
    OP["Operator (Human CPS)"] -->|"/agv/operator_cmd<br/>PAUSE | RESUME | RESET_FAULT"| CTRL
    CTRL -->|"/cmd_vel<br/>geometry_msgs/Twist"| SIM
    CTRL -->|"/agv/control_decision<br/>std_msgs/String (JSON)"| SUP["/cell_supervisor<br/>(latency + KPIs)"]
    SUP -->|"/agv/cell_telemetry<br/>std_msgs/String (JSON)"| DASH["/live_dashboard & MES"]
```

![System architecture and ROS 2 pub-sub dataflow](docs/figures/fig1_architecture.png)

### Key Safety & Control Properties

- **Multi-station tracking:** proportional velocity control (`kp = 0.85`, `max_speed = 1.0 m/s`, tolerance `0.06 m`) across `[2.5, 5.5, 8.0] m` with velocity invariant `0.0 <= v <= max_speed`.
- **Two-zone obstacle safety with hysteresis (`0.09 m`):**
  - Slowdown zone: enter at `<= 1.60 m`, exit at `> 1.69 m` (`AVOIDING_SLOWDOWN`, `v <= 0.35 m/s`).
  - Emergency hold zone: enter at `<= 0.75 m`, exit at `> 0.84 m` (`OBSTACLE_HOLD`, `v = 0.0 m/s`).
- **Fail-closed sensor watchdog (`0.35 s`):** if either `/odom` or `/obstacle_distance` exceeds `0.35 s` age, `cmd_vel` immediately drops to `0.0 m/s` and `SAFETY_FAULT` latches. Even if sensor streams recover, the cell remains latched until an explicit operator `RESET_FAULT` command is received while both sensors are fresh.
- **Discrete state machine (7 states):** `IDLE`, `NAVIGATING`, `AVOIDING_SLOWDOWN`, `OBSTACLE_HOLD`, `OPERATOR_PAUSED`, `SAFETY_FAULT`, `MISSION_COMPLETE`.

## Validation & KPI Summary

The table below compares the deterministic 20 Hz core campaign ([results/summary.json](results/summary.json)) side-by-side with the live 3-node ROS 2 Humble DDS container run ([results/ros2_live_telemetry.json](results/ros2_live_telemetry.json), 50 ms cycle budget):

| Run / Scenario | Mode | Samples / Msgs | Final State | Final Pos [m] | Transitions | Hold / Pause / Fault | Avg Latency [ms] | P95 Latency [ms] | Max Latency [ms] |
|---|---|---:|---|---:|---:|---|---:|---:|---:|
| `scenario_1_normal_mission` | Deterministic core | 320 | `MISSION_COMPLETE` | 7.9425 | 1 | 0 / 0 / 0 | 0.0582 | 0.0900 | 0.1718 |
| `scenario_2_obstacle_avoidance` | Deterministic core | 480 | `MISSION_COMPLETE` | 7.9343 | 4 | 1 / 0 / 0 | 0.0538 | 0.0816 | 0.1973 |
| `scenario_3_sensor_fault_injection` | Deterministic core | 160 | `SAFETY_FAULT` | 2.2882 | 1 | 0 / 0 / 1 | 0.0552 | 0.0853 | 0.1937 |
| `scenario_4_operator_pause_and_fault_reset` | Deterministic core | 440 | `MISSION_COMPLETE` | 7.9482 | 5 | 0 / 1 / 1 | 0.0551 | 0.0904 | 0.1820 |
| **Live ROS 2 Humble DDS Cell** | **Container DDS (20 Hz)** | **337** | **`MISSION_COMPLETE`** | **7.9411** | **6** | **0 / 1 / 0** | **7.8047** | **50.9556** | **52.8321** |

- In `scenario_2_obstacle_avoidance`, minimum true obstacle clearance is `0.7333 m` with a single clean hold transition (`obstacle_hold_count = 1`), confirming chattering-free hysteresis under `σ = 0.015 m` sensor noise.
- In the live ROS 2 Humble DDS run, all 6 topics (`/odom`, `/obstacle_distance`, `/cmd_vel`, `/agv/operator_cmd`, `/agv/control_decision`, `/agv/cell_telemetry`) were verified with real `PAUSE`/`RESUME` operator commands and obstacle slowdown (`IDLE` → `NAVIGATING` → `OPERATOR_PAUSED` → `NAVIGATING` → `AVOIDING_SLOWDOWN` → `NAVIGATING` → `MISSION_COMPLETE`).

![Scenario 4: Operator PAUSE/RESUME and conditional RESET_FAULT](docs/figures/fig7_scenario4_operator.png)

​- Although live ROS 2 Humble container DDS `p95` (`50.9556 ms`) and `max` (`52.8321 ms`) latencies sit around the `50 ms` (`20 Hz`) control-cycle budget due to container/DDS scheduling jitter (compared to `~0.05–0.20 ms` in the deterministic core), the mission still completed cleanly (`MISSION_COMPLETE`, `6` state transitions, `337` messages).

## Demo Video

A standalone 1–2 minute walkthrough video is available at [docs/videos/ipar4_demo.mp4](docs/videos/ipar4_demo.mp4) (`1280×720`, `30 fps`, H.264 + AAC, `66.23 s`), covering:

​- `pytest -v` (`8/8` deterministic tests) and the 4-scenario `20 Hz` campaign,
​- live operator interventions (`PAUSE`, `RESUME`, `RESET_FAULT`) and two-zone obstacle safety (`0.75 m` hold / `1.60 m` slowdown with `0.09 m` hysteresis),
​- `results/` KPI summary, ROS 2 Humble DDS telemetry (`337` messages, `6/6` topics), and `fig6` / `fig7` figures.

## Quick Start with Container (Podman / Docker)

[Containerfile](Containerfile) builds the package on `ros:humble-ros-base` inside `/ws`. [run_demo.sh](run_demo.sh) supports both Fedora Podman (`--security-opt label=disable`) and Docker:

```bash
./run_demo.sh normal      # Normal multi-station mission (ROS 2 Humble)
./run_demo.sh obstacle    # Two-zone obstacle avoidance (ROS 2 Humble)
./run_demo.sh fault       # Sensor fault injection & watchdog (ROS 2 Humble)
./run_demo.sh dashboard   # Live ANSI operator dashboard
./run_demo.sh test        # Run pytest + campaign inside container
```

## Native ROS 2 Humble Build & Run

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/narancslee/san_de9_ipar4.0.git san_de9_ipar4
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select san_de9_ipar4 --symlink-install
source install/setup.bash
```

Launch the 3-node cell:
```bash
ros2 launch san_de9_ipar4 ipar4_cell.launch.py
```

Send live operator commands on `/agv/operator_cmd`:
```bash
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'PAUSE'}"
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'RESUME'}"
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'RESET_FAULT'}"
```

Run the live ANSI terminal dashboard:
```bash
# Live ROS 2 mode (subscribes to /agv/cell_telemetry)
ros2 run san_de9_ipar4 live_dashboard --ros

# Standalone simulation or CSV replay without ROS 2
PYTHONPATH=. python3 -m san_de9_ipar4.live_dashboard --live-sim operator --speed 1.0
PYTHONPATH=. python3 -m san_de9_ipar4.live_dashboard --replay results/scenario_2_obstacle_avoidance.csv --speed 2.0
```

## Testing & Measurement Campaign

```bash
pip install -r requirements.txt
PYTHONPATH=. pytest -v
PYTHONPATH=. python3 run_campaign.py
python3 scripts/generate_figures.py
```

All 8 deterministic unit/scenario tests are defined in [test/test_ipar4_cell.py](test/test_ipar4_cell.py) and executed automatically on every push via [.github/workflows/ci.yml](.github/workflows/ci.yml).
