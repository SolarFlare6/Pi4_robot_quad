<div align="center">

# Pi4 Quadruped Robot (`Pi4_robot_quad`)

**An educational 14-DOF Raspberry Pi 4 quadruped robot with hybrid edge/GPU computer vision, PID pan/tilt object tracking, autonomous 2D mapping, voice interaction (Piper TTS + Groq AI), and real-time mobile control.**

[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%204-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=white)](https://www.raspberrypi.com/)
[![Python](https://img.shields.io/badge/Python-3.11%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://www.python.org/)
[![Vision](https://img.shields.io/badge/Vision-YOLO26%20%7C%20ONNX%20NanoTrack-00FFFF?style=for-the-badge&logo=opencv&logoColor=black)](https://opencv.org/)
[![Protocol](https://img.shields.io/badge/Control-MachineMake%20DCP%20v1.0-7C4DFF?style=for-the-badge)](https://github.com/SolarFlare6/MachineMake)
[![Faculty](https://img.shields.io/badge/Thesis-FIKT%20Bitola-0052CC?style=for-the-badge)](https://fikt.uklo.edu.mk/)
[![License](https://img.shields.io/badge/License-MIT-green?style=for-the-badge)](LICENSE)

<br />

[Features](#key-features) · [Architecture](#system-architecture) · [MachineMake App](#companion-app--device-server-machinemake) · [`robot_pi`](#robot_pi--onboard-raspberry-pi-4-software) · [`server_laptop`](#server_laptop--offboard-gpu-vision--mapping-server) · [`walking_code`](#walking_code--leg-kinematics--gait-implementations) · [3D Models](#models--custom-3d-printed-parts) · [Schematics](#schematics--electronics-power-architecture--wiring) · [Credits](#credits--acknowledgments)

</div>

---

<p align="center">
  <img src="images/robot_front_standing.png" alt="Quadruped Robot Front Standing View" width="32%" />
  <img src="images/robot_front_camera.jpg" alt="2-DOF Pan/Tilt Camera and NeoPixel Strip" width="32%" />
  <img src="images/robot_rear_speakers.png" alt="Rear Stereo Speaker Module" width="32%" />
</p>

<p align="center">
  <img src="images/robot_top_view.png" alt="Top-Down Electronics View" width="32%" />
  <img src="images/robot_rear_glow.png" alt="Rear 3/4 View Standing" width="32%" />
</p>

> [!NOTE]
> **Academic Project:** Created as a college graduation thesis project (*"Development and Construction of an Educational Quadruped Robot"*) at the **Faculty of Information and Communication Technologies (FIKT) — Bitola, North Macedonia** ([fikt.uklo.edu.mk](https://fikt.uklo.edu.mk/)).

---

## Key Features

| Subsystem | Highlights |
| :--- | :--- |
| **Hybrid Vision & Tracking** | Runs **YOLO26n + ByteTrack** and **ONNX NanoTrack** on an offboard GPU laptop when connected, with automatic seamless fallback to onboard **ONNX NanoTrack** on the Raspberry Pi 4. |
| **Precision PID Pan/Tilt** | 2-DOF camera head with PID control, deadband filtering, tap/click-to-track selection, and automatic body-turn assist when targets leave the camera's field of view. |
| **Autonomous Mapping & Navigation** | Monocular ground-plane raycasting projects detections onto a live **120 × 120 (6 m × 6 m)** 2D Bayesian occupancy grid with a **Stop-Scan-Decide-Move** obstacle avoidance planner. |
| **Modular Quadruped Locomotion** | Smooth 50 Hz cosine-eased CPG gait in **Reduced Walking Mode** (toggleable live from the mobile app), plus standalone full-standing and interactive WASD gait scripts. |
| **Voice & Feedback** | Local **Piper TTS** speech synthesis through a custom dual-speaker stereo module, optional **Groq LLM** (`llama-3.3-70b-versatile`) voice Q&A, WS2812B RGB LED animations, and tonal buzzer melodies. |
| **MachineMake Ecosystem** | Real-time mobile control, live telemetry, QR-code pairing, and voice commands over **DCP v1.0** WebSockets (`ws://<ROBOT_IP>:8765`). |

---

## Repository Structure

```text
Pi4_robot_quad/
├── robot_pi/                         # Core Raspberry Pi 4 onboard software & DCP server
├── server_laptop/                    # Offboard GPU vision, tracking, mapping & autonomy server
├── walking_code/                     # Standalone leg movement & gait implementations
├── hardware_scripts_and_diagnostics/ # Hardware bring-up, calibration & OpenCV R&D scripts
├── models/                           # Custom 3D-printed STL models designed in Onshape
├── schematics/                       # Fritzing (.fzz) schematics and breadboard wiring diagrams
├── images/                           # Robot build & custom PCB showcase photos
├── .env.example                      # Environment variable template (Groq API key, IPs, ports)
├── requirements_pi.txt               # Python dependencies for Raspberry Pi 4
├── requirements_laptop.txt           # Python dependencies for the offboard laptop server
└── LICENSE                           # MIT License
```

---

## System Architecture

The robot uses a **hybrid edge + offboard architecture** so it can operate completely standalone on the Raspberry Pi 4 or seamlessly offload heavy deep-learning vision and 2D occupancy mapping to a GPU-equipped laptop over LAN.

```mermaid
flowchart LR
    App["MachineMake Mobile App<br/>(Flutter / Android)"]
    Pi["robot_pi (Raspberry Pi 4)<br/>30 Hz Superloop · DCP Server :8765<br/>PID Pan/Tilt · ONNX NanoTrack<br/>Reduced Gait (50 Hz) · Piper TTS + Groq"]
    Laptop["server_laptop (GPU PC)<br/>YOLO26n + ByteTrack · NanoTrack Offload<br/>Monocular Raycasting · 2D Occupancy Grid<br/>Stop-Scan-Decide-Move Planner"]
    HW["Hardware Layer<br/>PCA9685 (14 Servos) · MPU-6050 IMU<br/>WS2812B LEDs · Buzzer · Stereo Audio · USB Cam"]

    App <-->|"WebSocket JSON-RPC<br/>DCP v1.0 (:8765)"| Pi
    Pi -->|"ZeroMQ PUB + MessagePack<br/>Frames + IMU + State (:5555)"| Laptop
    Laptop -->|"ZeroMQ PUB + MessagePack<br/>Tracking + Nav Commands (:5556)"| Pi
    Laptop -.->|"UDP Auto-Discovery (:5557)"| Pi
    Pi <-->|"I2C / SPI / GPIO / V4L2"| HW
```

---

## Companion App & Device Server (MachineMake)

To control the robot, view live camera telemetry, tap-to-track objects, toggle walking modes, trigger voice commands, and monitor IMU data, I developed **MachineMake** — an application and protocol suite for building and controlling robotics and hardware projects:

- **MachineMake Mobile App:** [github.com/SolarFlare6/MachineMake](https://github.com/SolarFlare6/MachineMake)
- **MachineMake Device Server (DCP Implementation):** [github.com/SolarFlare6/machine_make_server](https://github.com/SolarFlare6/machine_make_server)

The Raspberry Pi hosts the MachineMake **Device Control Protocol (DCP v1.0)** WebSocket server on port `8765` with QR-code pairing, exposing robot capabilities (locomotion, camera pan/tilt, tap-to-track selection, autonomy toggle, reduced walking toggle, LED control, buzzer, IMU telemetry, and voice commands).

---

## `robot_pi` — Onboard Raspberry Pi 4 Software

`robot_pi` is the core application running directly on the Raspberry Pi 4 Model B. It coordinates hardware drivers, local vision, locomotion, voice synthesis, and networking in a **30 Hz real-time superloop** (`robot_pi/main_robot.py`).

### How It Works

- **Startup Sequence (`init_hooks.py`):**
  1. Centers the 2-DOF camera pan/tilt servos to `(Pan=90°, Tilt=52°)`.
  2. Plays a magenta LED startup animation (`animate_with_color(255, 0, 255)`).
  3. Plays an ascending C-major arpeggio on the buzzer (`['C4', 'E4', 'G4', 'C5']`).
  4. Announces its local IP address via Piper TTS: *"Hello World, I am running on the local network now. My IP address is: `<IP>`. You can connect through SSH or the Machine Make app."*
- **Hybrid Object Tracking (`vision/local_tracker.py` & `drivers/pan_tilt.py`):**
  - When `server_laptop` is connected, object tracking (YOLO26n + ByteTrack or tap-to-select NanoTrack) is offloaded to the laptop GPU.
  - When `server_laptop` is disconnected, `robot_pi` automatically falls back to lightweight local tracking using **ONNX NanoTrack** (`nanotrack_backbone_sim.onnx` + `nanotrack_head_sim.onnx`) and person detection.
  - A **PID Pan/Tilt controller** with deadband smoothly drives the camera servos (`CAM_X`: 90° center, `→180°` left, `→0°` right; `CAM_Y`: 52° center, `→0°` up, `→180°` down).
- **Autonomy & Target Body-Turn Assist:**
  - Autonomy only executes movement commands when explicitly enabled from the app or dashboard.
  - When tracking a target in autonomous mode, the camera follows the target first; if the target moves near the pan servo's range limits, the robot turns its body to keep the target centered.
- **Locomotion (`navigation/locomotion_placeholders.py`):**
  - Currently implements **Reduced Walking Mode** (`reduced_walking = True` by default) using a background 50 Hz Central Pattern Generator (CPG) gait, and returns smoothly to the reduced standing posture when stopped.
  - Exposes a DCP toggle (`set_reduced_walking`) so you can switch between reduced mode and full standing mode (currently placeholder stubs in `robot_pi`) directly from the MachineMake app.
- **Voice Commands, Piper TTS & Groq AI Assistant (`voice/`):**
  - Uses local **Piper TTS** (`jarvis-medium.onnx`) through Pygame mixer for speech output.
  - When a voice command is sent from the app, the robot acknowledges with a pleasant tone, green LED blink (`blink_oke`), and *"Alright executing request"*.
  - General questions asked via voice command can be answered using the **Groq API** (`llama-3.3-70b-versatile`) when `GROQ_API_KEY` is set.
- **DCP WebSocket Server (`device_server/`):**
  - Listens on `ws://0.0.0.0:8765`, prints a terminal QR code (and saves `qr_pairing.png`) for instant pairing with the MachineMake app.

### Prerequisites (Raspberry Pi 4)

1. **OS & Interfaces:** Raspberry Pi OS (64-bit / Debian 13 Trixie `aarch64`), Python 3.11+. Enable **I2C** and **SPI** via `sudo raspi-config`.
2. **Lock SPI Core Clock for WS2812B LEDs:** Add the following to `/boot/firmware/config.txt` (or `/boot/config.txt`) and reboot so the SPI NeoPixel timing stays locked at 800 kHz:
   ```ini
   dtparam=spi=on
   core_freq=500
   core_freq_min=500
   ```
3. **Install Dependencies:**
   ```bash
   pip install -r requirements_pi.txt
   pip install adafruit-circuitpython-servokit mpu6050-raspberrypi rpi_ws281x gpiozero psutil
   ```
4. **Optional — Environment Variables (Groq API Key, etc.):**
   Copy [`.env.example`](.env.example) to `robot_pi/.env` (or export in your shell):
   ```bash
   cp .env.example robot_pi/.env
   # Edit robot_pi/.env and set GROQ_API_KEY="gsk_..."
   ```

### How to Run `robot_pi`

```bash
python3 robot_pi/main_robot.py
```

- Scan the printed QR code with the **MachineMake** app (or connect directly to `<ROBOT_IP>:8765`).
- Type `qr` + `Enter` in the console at any time to regenerate a pairing QR code.

---

## `server_laptop` — Offboard GPU Vision & Mapping Server

`server_laptop` is an optional high-performance co-processing server designed to run on a laptop/PC with an NVIDIA CUDA GPU (developed on a Ryzen 7 + RTX 3050 Ti). It connects to the Raspberry Pi automatically via **UDP LAN auto-discovery** (port `5557`) and communicates over **ZeroMQ + MessagePack** (ports `5555` / `5556`).

### How It Works

- **Object Detection & Multi-Object Tracking (`vision/`):**
  - Runs **YOLO26n** (`yolo26n.pt`, configurable via `YOLO_MODEL`) on CUDA for real-time object detection.
  - Uses **ByteTrack** to assign persistent track IDs across frames (even through short occlusions) so the robot stays locked on the same object instead of jumping between detections.
  - Supports **click-to-track** selection offload using **ONNX NanoTrack** for arbitrary user-selected regions.
- **Monocular Distance Estimation & 2D Occupancy Mapping (`mapping/`):**
  - Projects the bottom center of each detected bounding box onto the ground plane using pinhole camera geometry, robot height (`0.18 m`), and live camera tilt + IMU pitch angles (**monocular ground-plane raycasting**).
  - Updates a **120 × 120 cell (6 m × 6 m, 5 cm/cell) 2D Bayesian occupancy grid map** in real time.
- **Autonomous Navigation Planner (`navigation/`):**
  - Uses a **Stop-Scan-Decide-Move** cycle: pauses to sweep the camera left/right and accumulate reliable map observations before deciding whether to walk forward or turn away from obstacles closer than `SAFE_STOP_DISTANCE_M` (`0.45 m`).
- **Interactive Live Dashboard (`ui/`):**
  - Displays the annotated live camera feed, 2D occupancy grid map, tracked bounding boxes, estimated distances, and robot telemetry.
  - Click directly on any object in the dashboard video window to lock the robot's camera tracker onto it.

### Prerequisites (Laptop / PC)

1. Python 3.10+ and an NVIDIA GPU with CUDA (CPU fallback is supported, though slower).
2. Install dependencies:
   ```bash
   pip install -r requirements_laptop.txt
   ```
3. Allow TCP ports **5555**, **5556** and UDP port **5557** through your firewall on your local Wi-Fi network.

### How to Run `server_laptop`

```bash
python server_laptop/main_server.py
```

<details>
<summary><strong>Environment Variables Reference (<code>robot_pi</code> &amp; <code>server_laptop</code>)</strong></summary>

| Variable | Default | Used By | Description |
| :--- | :--- | :--- | :--- |
| `GROQ_API_KEY` | *(empty)* | `robot_pi` | Enables Groq LLM voice Q&A |
| `GROQ_MODEL` | `llama-3.3-70b-versatile` | `robot_pi` | Groq model used for voice answers |
| `PERF_SERVER_IP` | Auto-discovered | `robot_pi` | Fallback IP for `server_laptop` |
| `PERF_STREAM_PORT` | `5555` | Both | ZeroMQ stream port (Pi → Laptop) |
| `PERF_CMD_PORT` | `5556` | Both | ZeroMQ command port (Laptop → Pi) |
| `PERF_DISCOVERY_PORT` | `5557` | Both | UDP LAN auto-discovery broadcast port |
| `CAMERA_INDEX` | `0` | `robot_pi` | V4L2 `/dev/videoX` index for USB camera |
| `ROBOT_IP` | *(auto)* | `server_laptop` | Explicit Raspberry Pi IP if UDP broadcast is blocked |
| `YOLO_MODEL` | `yolo26n.pt` | `server_laptop` | Ultralytics YOLO weights file (`yolo26n.pt`, `yolo26s.pt`, etc.) |

</details>

---

## `walking_code` — Leg Kinematics & Gait Implementations

The `walking_code/` folder contains the standalone Python scripts developed to design, calibrate, and test all leg postures and walking gaits on the quadruped's 12 leg servos.

> [!IMPORTANT]
> **Integration Status in `robot_pi`:** Currently, **only Reduced Walking Mode** is integrated into `robot_pi` (`reduced_walking = True` by default, toggleable from the MachineMake app). Full Standing Mode (`reduced_walking = False`) is currently left as placeholders in `robot_pi/navigation/locomotion_placeholders.py` and can be run standalone via `walking_code/full_stand.py`.

### Scripts Overview

| Script | Mode | Purpose & Key Functions | How to Run |
| :--- | :--- | :--- | :--- |
| **`reduced_walking.py`** | Reduced Mode (knees folded & unpowered) | Core reduced-mode gait library and scripted test runner. Uses a smooth cosine-eased 50 Hz gait wave (`gait_wave`) across the 4 thigh servos (`FL=3, FR=6, BL=9, BR=12`) while holding shoulders fixed and keeping lower leg (knee) servos unpowered to minimize power draw and torque load. Key functions: `stand_up_reduced()`, `return_to_stand()`, `rest_down()`, `run_gait(cycles, left_dir, right_dir)`, `direction_test()`. | Edit `run_mode` at the top (`"stand"`, `"walk"`, `"backward"`, `"turn_left"`, `"turn_right"`, `"direction_test"`), then run:<br>`python3 walking_code/reduced_walking.py` |
| **`wasd_reduced_walking.py`** | Reduced Mode (Interactive) | Real-time keyboard teleoperation built on the reduced walking gait. Runs a continuous non-blocking control loop that smoothly eases into walking/turning while a key is held and returns to the reduced standing pose when released. Keys: **`W`** (forward), **`S`** (backward), **`A`** (turn left), **`D`** (turn right), **`Space`** (stop/stand), **`R`** (rest down), **`Q`** (quit & release servos). | `python3 walking_code/wasd_reduced_walking.py` |
| **`reduced_walk_n_stand.py`** | Reduced Mode (Combined) | Combined stand-and-walk prototype with configurable `knees_energized`, `log_tilt` (optional MPU-6050 pitch/roll logging), and `direction_test()` to verify `THIGH_FORWARD_SIGN` per leg. | `python3 walking_code/reduced_walk_n_stand.py` |
| **`full_stand.py`** | Full Standing Mode (all 12 leg servos) | Full-height standing sequence using all 3 joints per leg (shoulders, thighs, and knees) with smooth cosine interpolation (`move_servos_smooth`) and staged leg-pair lifting to limit peak current spikes. Key functions: `init_servo_ranges()`, `stand_up()`, `sit_down()` / `rest_down()`. | `python3 walking_code/full_stand.py` |

---

## `hardware_scripts_and_diagnostics` — Development & Diagnostic Tools

This directory contains the standalone scripts, hardware wrappers, and early prototypes used to develop, test, and calibrate every subsystem of the robot before integrating them into `robot_pi`:

- **Low-Level Hardware Drivers:** `servo_driver_imp.py` (PCA9685), `servo_imp.py`, `gyro_imp.py` (MPU-6050), `rgb_led_imp.py` (WS2812B SPI), `mini_speaker_imp.py` (buzzer melodies), `speaker_audio_imp.py` (Piper TTS + Pygame).
- **Calibration & Diagnostics (`testing_scripts/`, `new_diagnostic.py`, `servo_diag.py`, `manual_servo_ctrl.py`, `advanced_manual_servo_ctrl.py`):** Interactive utilities to find per-servo mechanical limits, zero angles, and verify I2C/IMU communication.
- **IMU Auto-Leveling & Kinematics Prototypes:** `auto_level_robo.py`, `fixed_standing_auto_level.py`, `full_leveling.py`, `improved_standing_leveling.py`, `kinematics_start.py`, `kinematics_imp.py`, `robo_stand_script.py`, `walking_scr.py`.
- **Computer Vision Prototypes (`openCV_work/`):** Early vision experiments including `onnx_tracking.py` (ONNX NanoTrack prototype later adapted into `robot_pi`), `simple_select_tracking.py`, `tracking_with_model.py`, and `follow_hand_script.py`.

---

## `models` — Custom 3D-Printed Parts

The robot's base mechanical chassis and leg structure are based on the open-source **SpotMicroESP32** design ([michaelkubina/SpotMicroESP32](https://github.com/michaelkubina/SpotMicroESP32/tree/master/)). Around this chassis, all custom mounts, housings, electronics decks, and reinforced mechanical parts were designed from scratch in **Onshape**, sliced in **Cura**, and 3D-printed in PLA on a **Creality Ender 2 Pro**:

- **Print Settings:** `0.28 mm` layer height · `0.8 mm` wall thickness · `20%` infill · `200 °C` nozzle · `55–60 °C` bed · `70 mm/s` print speed.

<details open>
<summary><strong>Custom Model Catalog (<code>models/</code>)</strong></summary>

| Folder / File | Included STL Parts | Description |
| :--- | :--- | :--- |
| **`camera_mounts_models/`** | `pibot_cam_case_v2.stl`, `cam_case_lid_v4.stl`, `servo_cam_mount_pi_robot.stl`, `servo_y_axis_mount.stl` | 2-DOF pan/tilt MG90S servo brackets and protective enclosure for the front USB camera. |
| **`main_plate_parts/`** | `bottom_mnt_plate_pi4r.stl`, `main_plate_lp1.stl`, `main_plate_lp2.stl`, `pi4r_mp1.stl`, `pi4r_mp2.stl` | Multi-tier upper electronics deck mounting the Raspberry Pi 4, PCA9685 driver, and custom main perfboard onto the chassis. |
| **`servo_power_distribution_models/`** | `pi4r_servo_power_distribution_mounting_plate.stl`, `srv_pwr_brd_support1.stl`, `srv_pwr_brd_support2.stl`, `power_supply_models/pi4r_power_case.stl`, `power_supply_models/pi4r_powercase_lid.stl` | Mounting frame and supports for the custom high-current servo power distribution board plus an enclosure for the XL4016 8A DC-DC buck converter. |
| **`speaker_module/`** | `pi4r_speaker_case.stl`, `pi4r_spk_lid.stl`, `pi4r_spkr_mount.stl`, `speaker_support_pi4r.stl` | Rear dual stereo speaker housing and amplifier mounting brackets. |
| **`servo_arm_models/`** | `servo_arm_cst_25t.stl`, `servo_arm_renforced_v2.stl` – `v4.stl`, `servo_head_connector.stl`, `chamf_thick.stl`, `chm_thc_reduced.stl`, `new_chmf_srv.stl`, `serv_arm_chamf.stl`, `serv_arm_heat_press.stl`, `srv_thick.stl` | Custom reinforced 25T servo horns and heat-press insert variants iterated for leg joint durability. |
| **Top-level accessories** | `fan_mount_pi4.stl`, `pi4r_ledp_mount.stl`, `small_spacer.stl` | Active Raspberry Pi 4 CPU cooler mount, front 8-LED WS2812B NeoPixel strip bracket, and standoffs. |

</details>

---

## `schematics` — Electronics, Power Architecture & Wiring

To prevent brownouts and voltage drops on the Raspberry Pi 4 when multiple high-torque leg servos move simultaneously, the electronics are split into **three isolated power rails** sharing a common ground (`GND`):

1. **Rail 1 — Logic & Peripherals (`5V / 2.5A` via USB-C Power Bank):** Powers the Raspberry Pi 4, MPU-6050 IMU (`3.3V`), PCA9685 logic (`3.3V`), WS2812B 8-LED strip (`5V`), tonal buzzer, active CPU cooler, and PAM8403/PAM8406 stereo audio amplifier (`5V`).
2. **Rail 2 — Camera & Shoulder Servos (`5V / 4A` → PCA9685 `PWRIN`):** Powers the 2× MG90S pan/tilt camera servos and 4× DS3218MG shoulder servos directly through the PCA9685 power rail.
3. **Rail 3 — High-Load Leg Servos (`12V 10A` → XL4016 8A Buck Converter @ `5.8V–6.0V`):** Routed through a custom **Servo Power Distribution Perfboard** so the 8 high-load thigh and knee DS3218MG servos draw power directly from the buck converter while receiving only PWM signal lines from the PCA9685.

### Custom Perfboards

<p align="center">
  <img src="images/pcb_main_board.jpg" alt="Custom Main Perfboard with MPU-6050" width="46%" />
  <img src="images/pcb_servo_power_board.jpg" alt="Custom Servo Power Distribution Board" width="46%" />
</p>

### Circuit Schematics & Wiring Diagrams (`schematics/`)

#### 1. Main Control Circuit (Raspberry Pi 4, PCA9685, MPU-6050, WS2812B LEDs, Buzzer)
<p align="center">
  <img src="schematics/main_circuit_schem.png" alt="Main Circuit Schematic" width="48%" />
  <img src="schematics/main_circuit_bb.png" alt="Main Circuit Breadboard Wiring" width="48%" />
</p>

#### 2. Servo Connections & Isolated Power Distribution
<p align="center">
  <img src="schematics/servo_connections_and_power_schem.png" alt="Servo Power Schematic" width="48%" />
  <img src="schematics/servo_connections_and_power_bb.png" alt="Servo Power Breadboard Wiring" width="48%" />
</p>

#### 3. Stereo Audio Interface (3.5 mm Jack + PAM8403/PAM8406 Amplifier + Dual Speakers)
<p align="center">
  <img src="schematics/audio_interface_schem.png" alt="Audio Interface Schematic" width="48%" />
  <img src="schematics/audio_interface_bb.png" alt="Audio Interface Breadboard Wiring" width="48%" />
</p>

### Raspberry Pi 4 Pinout & Peripheral Connections

| Peripheral | Interface / Bus | Raspberry Pi 4 Pins | Notes |
| :--- | :--- | :--- | :--- |
| **PCA9685 16-Ch PWM Driver** | I2C (`0x40`) | `GPIO2` (SDA), `GPIO3` (SCL), `3.3V`, `GND` | Drives all 14 servo PWM channels |
| **MPU-6050 (GY-521) IMU** | I2C (`0x68`) | `GPIO2` (SDA), `GPIO3` (SCL), `3.3V`, `GND` | Shared I2C bus; accelerometer + gyroscope |
| **WS2812B 8-LED Strip** | SPI0 MOSI | `GPIO10` (Pin 19), `5V`, `GND` | 800 kHz NeoPixel via `spidev0.0` (`core_freq=500`) |
| **Tonal Buzzer** | GPIO PWM | `GPIO23`, `GND` | Driven via `gpiozero.TonalBuzzer` |
| **USB Camera** | USB (V4L2) | USB Port (`/dev/video0`) | `640×480 @ 30 FPS` on 2-DOF pan/tilt head |
| **Stereo Audio Output** | Analog 3.5 mm | 3.5 mm Audio Jack (`plughw:2,0`) | Feeds PAM8403/PAM8406 amp (`5V`) + 2 speakers |

### PCA9685 Servo Channel Map

| Channel | Joint / Function | Servo Model | Power Rail |
| :---: | :--- | :--- | :--- |
| `0` | Camera Pan (`CAM_X`: 90° center, →180° left, →0° right) | MG90S | Rail 2 (`5V 4A`) |
| `1` | Camera Tilt (`CAM_Y`: 52° center, →0° up, →180° down) | MG90S | Rail 2 (`5V 4A`) |
| `2`, `3`, `4` | Front-Left: Shoulder (`2`), Thigh (`3`), Knee (`4`) | DS3218MG | Shoulder: Rail 2 · Thigh/Knee: Rail 3 (`6V`) |
| `5`, `6`, `7` | Front-Right: Shoulder (`5`), Thigh (`6`), Knee (`7`) | DS3218MG | Shoulder: Rail 2 · Thigh/Knee: Rail 3 (`6V`) |
| `8`, `9`, `10` | Back-Left: Shoulder (`8`), Thigh (`9`), Knee (`10`) | DS3218MG | Shoulder: Rail 2 · Thigh/Knee: Rail 3 (`6V`) |
| `11`, `12`, `13` | Back-Right: Shoulder (`11`), Thigh (`12`), Knee (`13`) | DS3218MG | Shoulder: Rail 2 · Thigh/Knee: Rail 3 (`6V`) |

---

## Troubleshooting

<details>
<summary><strong>Common Setup Issues &amp; Fixes</strong></summary>

- **WS2812B LEDs flicker or freeze on a solid color:** Ensure SPI is enabled (`ls -l /dev/spidev*`) and `core_freq=500` / `core_freq_min=500` are set in `/boot/firmware/config.txt`, then verify with `vcgencmd measure_clock core`.
- **`server_laptop` does not auto-connect to `robot_pi`:** Windows Firewall or a VPN can block UDP broadcast discovery on port `5557`. Allow Python on private networks or explicitly set `ROBOT_IP=<PI_IP>` when starting `server_laptop`.
- **I2C devices (`0x40` / `0x68`) not detected:** Run `i2cdetect -y 1` on the Pi and verify common `GND` and `3.3V` logic power to both the PCA9685 and MPU-6050.
- **USB Camera fails to open:** Check available devices with `v4l2-ctl --list-devices` and set `CAMERA_INDEX` in `.env` if needed.

</details>

---

## Roadmap

- [x] Reduced Walking Mode (50 Hz CPG gait) integrated into `robot_pi` with live app toggle
- [x] Hybrid offboard YOLO26n + ByteTrack / onboard ONNX NanoTrack object tracking with PID Pan/Tilt
- [x] Stop-Scan-Decide-Move autonomy with 2D Bayesian occupancy grid & body-turn target assist
- [x] Piper TTS + Groq LLM voice assistant integration
- [ ] Full 12-DOF Standing & Dynamic Trot Gait integration into `robot_pi`
- [ ] Real-time IMU Active Body Stabilizer in `robot_pi`

---

## Credits & Acknowledgments

- **Academic Institution:** This robot was built as my undergraduate graduation thesis project (*"Development and Construction of an Educational Quadruped Robot"*) at the **Faculty of Information and Communication Technologies (FIKT) — St. Kliment Ohridski University, Bitola** ([fikt.uklo.edu.mk](https://fikt.uklo.edu.mk/)).
- **Special Thanks to My Professor & Mentor:** A huge thank you to **Prof. Dr. Aleksandar Markoski** for mentoring this graduation project, providing the mechanical chassis and hardware parts, and supporting the development of this robot from start to finish.
- **Base Chassis Design:** The mechanical quadruped chassis is based on the open-source **SpotMicroESP32** project by Michael Kubina ([github.com/michaelkubina/SpotMicroESP32](https://github.com/michaelkubina/SpotMicroESP32/tree/master/)). All custom electronics mounts, camera pan/tilt brackets, power distribution housings, speaker enclosures, and reinforced servo arms were designed around this chassis.
- **Author:** **Damjan Veljanovski** ([github.com/SolarFlare6](https://github.com/SolarFlare6))

---

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.
