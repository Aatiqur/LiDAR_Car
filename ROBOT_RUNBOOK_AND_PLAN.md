# Autonomous Mobile Robot — Master Plan, Circuit Architecture & Execution Runbook

> **Source basis:** Synthesized from `run.pdf` (89-page hardware/ROS 2 debugging & thesis log), workspace files (`slam_live_server.py`, `slam_live.html`, `start_slam_web.sh`), and direct inspection of `shourv-pi` (`ROS 2 Jazzy`, `esp32_ros_bridge`, `rplidar_ros`, `robot_web`, `robot_flash`).

---

## 1. What You Want (Goals & Requirements)

1. **Working ESP32 USB-UART Motor Drive:**
   - Reliable wheel motion from ROS 2 `/cmd_vel` → `esp32_ros_bridge` → ESP32 (`MOTOR,<left_pwm>,<right_pwm>\n` at `115200` baud), working properly with whichever battery pack (`8.4 V` 2S or `14.0 V`) is connected.
2. **Real-Time RViz2-Style Mapping & Control Web Interface (`http://shourv-pi.local:8080`):**
   - **RViz2 simulator look & feel:** Blank (transparent) free space showing the `1.0 m` reference grid, shaded unknown space, crisp high-contrast walls, Red/Green TF axes at `(0,0)` and `base_link`, classic red `/scan` LiDAR dots, green planned path, odometry trail, and live cursor `(x, y)` coordinates.
   - **Manual Control:** Responsive D-pad (with pointer capture) + keyboard (`W/A/S/D` / Arrows) + speed sliders + front obstacle guard + `Space` emergency stop.
   - **Autopilot — Auto-Explore Room:** Autonomous frontier exploration using live `slam_toolbox` `/map` + reactive LiDAR obstacle avoidance to map an unknown room without hitting walls/obstacles.
   - **Autopilot — Click-to-Goal:** Click any location on the live map to plan and drive there autonomously.
   - **Map Export:** Save live maps directly to `~/maps/<name>.pgm` + `.yaml`.
3. **Saved-Map Autonomous Navigation & Planner Benchmarking (`/lab`):**
   - Run `Nav2` + `AMCL` on a saved map (`start_all.sh`), auto-localize (`>= 90%` laser fit), navigate dynamically around moving obstacles (`~40 cm` gaps for the `27 × 27 cm` chassis), and optionally collect multi-planner trials (`A*`, `Dijkstra`, `Theta*`, `Hybrid A*`, `RRT`, `RRT*`, `Selector`) in `/lab` (`trials.csv`).

---

## 2. System Hardware, Coordinate Frames & Circuit Diagram

### 2.1 Verified Hardware & Serial Mapping (`shourv-pi`)

| Subsystem | Device / Chip | Persistent Path / Port | Config / Notes |
|---|---|---|---|
| **Compute** | Raspberry Pi (`aarch64`, Ubuntu, ROS 2 Jazzy) | Host: `shourv-pi.local` | User: `shourv`, workspace: `~/ros2_ws`, web: `~/robot_web` |
| **Motor & Sensor MCU** | ESP32 via QinHeng CH340 (`1a86:7523`) | `/dev/ttyUSB0` → `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` | `115200` baud; resets on serial open (~35–45 s IMU calibration) |
| **2D LiDAR** | RPLIDAR via Silicon Labs CP2102 (`10c4:ea60`) | `/dev/ttyUSB1` → `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` | `115200` baud, `~7.1 Hz`, `frame_id:=laser`, mounted **180° reversed** |
| **Chassis** | 2WD Differential Drive + Front Caster | `27 × 27 cm` (`[-0.04..0.235] × [-0.135..0.135]` m) | Drive wheels at rear (`70 mm` dia, `wheel_base = 0.232 m`), caster & Pi at front |
| **Encoders & IMU** | Wheel encoders (`374 CPR`) + onboard IMU | Streamed in `ROS,...` 16-field CSV at `~19.7 Hz` | `LEFT_TICK_SIGN = -1`, `RIGHT_TICK_SIGN = +1`, `ODOM_SCALE = 1.0997` |

### 2.2 Electrical & Communication Block Diagram

```text
+------------------------------------------------------------------------------+
|                              POWER ARCHITECTURE                              |
|                                                                              |
|  [Battery Pack: 8.4V (2S) OR 14.0V]                                          |
|          |                                                                   |
|          +---> [Main Motor Power Switch] ---> [L298N Motor Driver (+12V/GND)]|
|          |                                      ^   ^   ^          |         |
|          +---> [5V Buck Regulator]              |   |   |          | Motor   |
|                      |                IN1=16 ---+   |   |          | Outputs |
|                      v                IN2=17 -------+   |          v         |
|              [Raspberry Pi 5V]        ENA=27 (PWM) -----+   [Left/Right DC   |
|                 |         |           IN3=18, IN4=19,        Motors +        |
|     USB-UART    |         | USB-UART  ENB=14 (PWM) --------> 374 CPR Encoders|
|   (/dev/ttyUSB1)|         | (/dev/ttyUSB0)                         |         |
|   CP2102 115200 |         | CH340 115200                           |         |
|                 v         v           L_ENC(32,33) / R_ENC(25,26) <+         |
|            [RPLIDAR]   [ESP32] <---- I2C (0x68) ------------ [MPU6050 IMU]   |
+------------------------------------------------------------------------------+
```

**Verified ESP32 Firmware Pinout (`FinalCode_ROS_SAFE_SERIAL.ino`):**
- **Motor Driver (L298N):** Left `IN1=GPIO16`, `IN2=GPIO17`, `ENA=GPIO27`; Right `IN3=GPIO18`, `IN4=GPIO19`, `ENB=GPIO14` (`1000 Hz` 8-bit LEDC PWM, `MAX_PWM = 120`)
- **Encoders:** Left `A=GPIO32`, `B=GPIO33`; Right `A=GPIO25`, `B=GPIO26` (`374 CPR`)
- **IMU:** `MPU6050` at I2C address `0x68`

> **Critical Power Note from `run.pdf` (p. 41 & p. 78):**
> - The **ESP32 stays powered over 5 V USB** from the Raspberry Pi even when the **Motor Power Switch is OFF**. That is why `/odom` (`19.7 Hz`) and `MOTOR,...` logs can still appear while encoders remain `[0, 0]`.
> - Flipping the motor switch on/off while sharing the battery rail caused Pi brownout reboots in earlier tests (p. 41). Always power on motor supply cleanly before launching ROS nodes, and keep the switch accessible for emergency shutoff.

### 2.3 ROS 2 Data Flow & Coordinate Frames

```mermaid
flowchart LR
    ESP32["ESP32 (/dev/ttyUSB0, 115200)"] -- "ROS,... CSV (~19.7 Hz)" --> Bridge["esp32_ros_bridge\n(/odom, /imu, /encoder)"]
    Bridge -- "MOTOR,L,R\\n (<= ±120 PWM, 500ms watchdog)" --> ESP32
    Lidar["RPLIDAR (/dev/ttyUSB1, 115200)"] -- "LaserScan (~7.1 Hz)" --> RPLidarNode["rplidar_ros\n(/scan)"]
    Bridge -- "/odom" --> OdomTF["odom_tf_broadcaster\n(odom -> base_link)"]
    StaticTF["static_transform_publisher\nx=0.10, z=0.08, yaw=pi (180°)"] -- "base_link -> laser" --> TF["/tf & /tf_static"]
    OdomTF --> TF
    RPLidarNode -- "/scan" --> SLAM["slam_toolbox\n(/map, map -> odom)"]
    TF --> SLAM
    SLAM -- "/map" --> Web["slam_live_server.py\n(Port 8080)"]
    RPLidarNode -- "/scan" --> Web
    Bridge -- "/odom" --> Web
    Web -- "/cmd_vel" --> Bridge
    Browser["Browser RViz2 UI\n(http://shourv-pi.local:8080)"] <--> Web
```

### 2.4 Physical Chassis & Coordinate Frame Layout (Top View)

```text
                +y (Left, +0.135 m)
                        ^
                        |
        (-0.04, +0.135) +----------------------+ (+0.235, +0.135)
                        | [L Wheel]            |
                        |          (Pi /       |
   -x (Rear) <----------+ base_link  Caster)   +-----> +x (Forward, W key)
                        |  (0,0)     [LiDAR]   |
                        | [R Wheel]  x=+0.10   |
        (-0.04, -0.135) +----------------------+ (+0.235, -0.135)
                        |           yaw = 180° (laser +x points to -x rear)
                        v
                -y (Right, -0.135 m)
```

---

## 3. Why the Motor Stopped Working (Root-Cause Analysis)

From inspecting `esp32_ros_bridge/bridge_node.py`, `FinalCode_ROS_SAFE_SERIAL.ino`, `~/claude_logs/bridge.log`, and `run.pdf`:

1. **`BATTERY_VOLTS = 14.0` PWM Under-Scaling (Primary Software Mismatch):**
   - On **Nov 11** (`run.pdf` p. 78–80), `bridge_node.py` was tuned for a **14.0 V** battery pack:
     - `V_SCALE = 8.4 / 14.0 = 0.6`
     - `PWM_MIN_RUN = 42`, `PWM_KICK = 67`, `PWM_LIMIT = 72`
   - In **Nov 29** live logs (`bridge.log`), `esp32_ros_bridge` actively sent `MOTOR,67,67` → `MOTOR,72,72` and `MOTOR,-67,-67` over USB UART, **yet `/encoder` stayed `[0, 0]`**.
   - As documented in `run.pdf` (p. 12–13 & p. 80):
     - On an **8.4 V** pack, the robot needed **PWM `~100–112`** (`MAX_PWM = 120` in ESP32 firmware) to start both wheels reliably, and at **`7.35 V`** the left wheel stalled even at PWM `105`.
     - If you are currently running the **8.4 V** pack (or a low battery) with `BATTERY_VOLTS = 14.0`, PWM `67–72` cannot overcome motor static friction.
2. **ESP32 Hardware Power vs USB Power:**
   - If the motor power switch is off or battery voltage is `< 7.6 V`, the ESP32 still communicates over USB (`odom_hz ~ 19.7 Hz`), while the H-bridge has no drive power.
3. **Non-symlinked Colcon Install:**
   - `/home/shourv/ros2_ws/install/esp32_ros_bridge/lib/python3.12/site-packages/esp32_ros_bridge/bridge_node.py` is a **regular file copy**, not a symlink. Any edit to `~/ros2_ws/src/esp32_ros_bridge/...` requires running `colcon build --packages-select esp32_ros_bridge` (or re-sourcing `install/setup.bash`).
4. **Already Fixed in `slam_live_server.py` & `slam_live.html`:**
   - Added immediate `/cmd_vel` publish in `POST /drive` (instead of waiting up to `100 ms`).
   - Added `setPointerCapture` and removed `pointerleave` auto-stop on D-pad buttons so holds aren't cut off in `3 ms`.
   - Updated `slam_live.html` to RViz2 style with blank (transparent) free space.

---

## 4. What To Do When Raspberry Pi Comes Online (Execution Plan)

> **Wait for user confirmation:** Do not move motors until the user confirms wheels are lifted off the ground (`chaka tola`) or the floor around the robot is clear.

### Phase 0 — Pre-Flight Hardware Check (User)
1. Measure battery voltage with a multimeter and confirm whether the **8.4 V** pack or **14.0 V** pack is connected (charge if `< 7.8 V` on 2S).
2. Turn ON the motor power switch and power ON the Raspberry Pi.
3. Place the robot on a box/stand so **both drive wheels are lifted off the floor** for the initial motor verification.

### Phase 1 — Verify SSH & USB Devices
1. Connect to `shourv@shourv-pi.local` (or current DHCP/hotspot IP).
2. Confirm both serial symlinks exist:
   - ESP32: `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` (`ttyUSB0`)
   - LiDAR: `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0` (`ttyUSB1`)

### Phase 2 — Fix `BATTERY_VOLTS` Scaling & Verify USB-UART Motors
1. Update `esp32_ros_bridge/bridge_node.py` so `BATTERY_VOLTS` is configurable via a **ROS 2 parameter** (default matching the active battery, e.g., `8.4` or `14.0`, plus a live runtime update service/parameter or `slam_live.html` selector), keeping the safety backup `bridge_node_backup_before_param.py`.
2. Rebuild `esp32_ros_bridge`:
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ~/ros2_ws && colcon build --packages-select esp32_ros_bridge
   ```
3. Run a controlled **wheels-lifted** USB-UART diagnostic (stopping `bridge_node` temporarily, waiting up to `45 s` for ESP32 boot/IMU calibration after port open, pulsing `MOTOR,95,95` and `MOTOR,120,120` for `0.6 s`, verifying `/encoder` `delta_ticks != 0` on **both** left and right wheels, then sending `MOTOR,0,0`).
   - Confirm left wheel counts negative on forward (`LEFT_TICK_SIGN = -1`) and right wheel counts positive (`RIGHT_TICK_SIGN = +1`).
   - If `PWM 120` still yields `[0, 0]` ticks, stop immediately and check motor switch / wiring / battery voltage.

### Phase 3 — Start RViz-Style Live SLAM & Test Control
1. Launch the full SLAM + Web stack:
   ```bash
   bash ~/robot_web/start_slam_web.sh
   ```
2. Wait **~40–45 seconds** without touching the robot so the ESP32 finishes IMU calibration and `/odom` stabilizes (`~19.7 Hz`, `0.00°` stationary yaw drift).
3. Verify endpoints:
   - `GET http://shourv-pi.local:8080/` → `200` (RViz2 Live SLAM UI)
   - `GET http://shourv-pi.local:8080/state.json` → `sensors_ok: true`, `pose_frame: "map"`, `scan_hz ~ 7.0`, `odom_hz ~ 19.7`, `available: true`.
4. **Test Manual Control (wheels lifted first, then on floor):**
   - Hold `▲ Fwd`, `▼ Back`, `◀ Left`, `Right ▶` (or `W/A/S/D`) and verify both wheels respond smoothly and stop cleanly on release / `Space`.
5. **Test Autopilot Room Mapping on Floor:**
   - Prepare arena per `run.pdf` (p. 23 & p. 28): cardboard/walls at least `10–15 cm` taller than LiDAR height, no shiny/transparent obstacles at laser height, gaps `>= 40–60 cm`, operator stands still while mapping.
   - Click **Auto-Explore** (or **Click-to-Goal**) in the RViz2 web UI and watch the live map build in real time (blank free space, shaded unknown, crisp walls, red `/scan` dots).
   - When done, click **Save** in the UI to save `~/maps/<name>.pgm` + `.yaml`.

### Phase 4 — Optional Nav2 & `/lab` Multi-Planner Mode
When switching from SLAM mapping to saved-map `Nav2` navigation & thesis trials:
1. Run `bash ~/robot_web/start_all.sh` (stops SLAM, launches `AMCL` + `Nav2` + `lab_server.py` on port `8080`).
2. Open `http://shourv-pi.local:8080/lab`, click **Auto-localize** (verify green laser fit `>= 90%`), enter measured **Battery V**, and run `A*`, `Dijkstra`, `Theta*`, `Hybrid A*`, `RRT`, `RRT*`, or `Selector` trials.

---

## 5. Quick Operational Checklist & Gotchas (From `run.pdf`)

- **Do NOT touch the robot for 45 seconds** whenever `esp32_ros_bridge` starts or restarts (ESP32 resets on serial open and calibrates IMU).
- **Do NOT run SLAM and Nav2 at the same time** (both fight over `map -> odom` TF and spike Pi CPU load). Use `start_slam_web.sh` for live mapping/exploration, or `start_all.sh` for saved-map Nav2.
- **Check battery voltage before every run:** Below `~7.6–7.8 V` (on 2S) the left wheel stalls during turns; always match `BATTERY_VOLTS` in `bridge_node.py` to the pack in use (`8.4` vs `14.0`).
- **LiDAR mounting:** `yaw = 3.14159265` (`180°`) and `x = +0.10 m` must always be kept in `static_transform_publisher` so obstacles and collision avoidance face the true front of the robot.
- **Safe shutdown:** Click **STOP** in the UI, shut down the Pi (`sudo shutdown -h now`), then switch off motor power.
