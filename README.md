# san_de9_ipar4

Ipar 4.0 kiberfizikai intralogisztikai AGV-cella ROS 2 Humble Python csomag a Széchenyi István Egyetem **Ipar 4.0 technológiák (`GKNB_INTM087`)** kurzusához.

- **Szerző:** Sánta Roland (`DE95M9`)
- **Szak:** Mérnökinformatikus BSc (nappali tagozat)
- **Licenc:** MIT ([LICENSE](LICENSE))

## Rendszerarchitektúra

A rendszer három ROS 2 csomópontból, egy terminálos élő megjelenítőből és egy ROS-független, determinisztikus szabályozási magból (`san_de9_ipar4/core_logic.py`) áll, amely 20 Hz-es (50 ms ciklusidejű) zárt hurkú intralogisztikai működést valósít meg:

```mermaid
graph LR
    SIM["/agv_simulator<br/>(20 Hz kinematika + zaj)"] -->|"/odom<br/>nav_msgs/Odometry"| CTRL["/agv_controller<br/>(core_logic + watchdog)"]
    SIM -->|"/obstacle_distance<br/>std_msgs/Float32"| CTRL
    OP["Operátor (Emberi CPS)"] -->|"/agv/operator_cmd<br/>PAUSE | RESUME | RESET_FAULT"| CTRL
    CTRL -->|"/cmd_vel<br/>geometry_msgs/Twist"| SIM
    CTRL -->|"/agv/control_decision<br/>std_msgs/String (JSON)"| SUP["/cell_supervisor<br/>(késleltetés + KPI)"]
    SUP -->|"/agv/cell_telemetry<br/>std_msgs/String (JSON)"| DASH["/live_dashboard & MES"]
```

### Fő komponensek

1. **`san_de9_ipar4/core_logic.py`** (ROS-független mag):
   - Többállomásos intralogisztikai pályakövetés (`[2.5, 5.5, 8.0] m`), sebesség-invariáns: `0.0 <= v <= max_speed`.
   - Kétzónás akadályvédelem hiszterézissel (`h = 0.09 m`): lassítási zóna (`<= 1.60 m`, kilépés `> 1.69 m`, max. `0.35 m/s`) és vészmegállási zóna (`<= 0.75 m`, kilépés `> 0.84 m`, `0.0 m/s`).
   - Fail-closed szenzor-watchdog: ha `/odom` vagy `/obstacle_distance` kora `> 0.35 s`, azonnali `0.0 m/s` parancs és reteszelt `SAFETY_FAULT` állapot, amely visszatérő szenzorjelek esetén is reteszelve marad operátori `RESET_FAULT` nyugtázásig.
   - Aktív emberi CPS interfész: `PAUSE` (`OPERATOR_PAUSED`), `RESUME` és feltételes `RESET_FAULT` (csak friss szenzoroknál elfogadott).
   - 7-állapotú diszkrét állapotgép: `IDLE`, `NAVIGATING`, `AVOIDING_SLOWDOWN`, `OBSTACLE_HOLD`, `OPERATOR_PAUSED`, `SAFETY_FAULT`, `MISSION_COMPLETE`.
2. **`agv_simulator`**: 20 Hz-es 1D kinematikai és szenzorszimulátor Gauss-zajjal (`odom_noise_std=0.008 m`, `obstacle_noise_std=0.015 m`), akadály-ablakkal (`obstacle_position_m`, `obstacle_appear_s`, `obstacle_clear_s`) és hibainjektálással (`fault_inject_after_s`, `fault_clear_after_s`).
3. **`agv_controller`**: feliratkozik `/odom`, `/obstacle_distance` és `/agv/operator_cmd` topikokra, 20 Hz-en végrehajtja a `core_logic` lépést, és publikál `/cmd_vel` és `/agv/control_decision` (JSON) topikokra.
4. **`cell_supervisor`**: feliratkozik `/agv/control_decision` topikra, számítja az end-to-end késleltetést (`latency_ms`, `avg_latency_ms`, `max_latency_ms`) és az állapotváltásokat, majd publikál `/agv/cell_telemetry` (JSON) topikra.
5. **`live_dashboard`**: ANSI terminálos valós idejű megjelenítő ROS 2 (`/agv/cell_telemetry`) és standalone (`--live-sim`, `--replay`) módban.

## Gyors indítás konténerben (Podman / Docker)

A `Containerfile` `ros:humble-ros-base` alapra építi a csomagot `/ws` munkakönyvtárban. A `run_demo.sh` Fedora Podman (`--security-opt label=disable`) és Docker környezetben is futtatható:

```bash
./run_demo.sh normal      # Normál többállomásos küldetés (ROS 2 Humble)
./run_demo.sh obstacle    # Kétzónás akadályvédelem (ROS 2 Humble)
./run_demo.sh fault       # Szenzor-hibainjektálás és watchdog (ROS 2 Humble)
./run_demo.sh dashboard   # Élő terminálos operátori dashboard
./run_demo.sh test        # pytest + run_campaign.py konténerben
```

## Natív ROS 2 Humble telepítés és futtatás

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/narancslee/san_de9_ipar4.0.git san_de9_ipar4
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select san_de9_ipar4 --symlink-install
source install/setup.bash
```

Indítás:
```bash
ros2 launch san_de9_ipar4 ipar4_cell.launch.py
```

Operátori parancsok küldése élő futás közben:
```bash
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'PAUSE'}"
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'RESUME'}"
ros2 topic pub --once /agv/operator_cmd std_msgs/msg/String "{data: 'RESET_FAULT'}"
```

Élő terminálos dashboard indítása:
```bash
# ROS 2 módban (/agv/cell_telemetry feliratkozás)
ros2 run san_de9_ipar4 live_dashboard --ros

# Standalone szimuláció vagy CSV visszajátszás ROS 2 nélkül
PYTHONPATH=. python3 -m san_de9_ipar4.live_dashboard --live-sim operator --speed 1.0
PYTHONPATH=. python3 -m san_de9_ipar4.live_dashboard --replay results/scenario_2_obstacle_avoidance.csv --speed 2.0
```

## Tesztelés és mérési kampány

```bash
pip install -r requirements.txt
PYTHONPATH=. pytest -v
PYTHONPATH=. python3 run_campaign.py
python3 scripts/generate_figures.py
```

### Determinisztikus mérési kampány (`results/summary.json`)

| Forgatókönyv | Végső állapot | Végső pozíció [m] | Állapotváltás | Hold / Pause | Átlag / Max késleltetés [ms] |
|---|---|---:|---:|---:|---:|
| `scenario_1_normal_mission` | `MISSION_COMPLETE` | 7,9425 | 1 | 0 / 0 | 0,0582 / 0,1718 |
| `scenario_2_obstacle_avoidance` | `MISSION_COMPLETE` | 7,9344 | 4 | 1 / 0 | 0,0538 / 0,1973 |
| `scenario_3_sensor_fault_injection` | `SAFETY_FAULT` | 2,2882 | 1 | 0 / 0 | 0,0552 / 0,1937 |
| `scenario_4_operator_pause_and_fault_reset` | `MISSION_COMPLETE` | 7,9480 | 5 | 0 / 1 | 0,0551 / 0,1820 |

### Valós ROS 2 Humble DDS futtatási bizonyíték (`results/ros2_live_telemetry.json`)

A `Containerfile` alapján futtatott valós 3 node-os ROS 2 Humble cella (`ros2 launch san_de9_ipar4 ipar4_cell.launch.py`) élő DDS telemetria-mérése:
- **Rögzített `/agv/cell_telemetry` üzenetek:** 337 db
- **Észlelt állapotok:** `IDLE` → `NAVIGATING` → `OPERATOR_PAUSED` → `NAVIGATING` → `AVOIDING_SLOWDOWN` → `NAVIGATING` → `MISSION_COMPLETE`
- **Végső pozíció:** `7,9411 m` (`state_transitions = 6`, `operator_pause_count = 1`, `safety_fault_count = 0`)
- **Valós DDS késleltetés:** átlag `7,8047 ms`, P95 `50,9556 ms`, maximum `52,8321 ms`
