# Jeff

<p align="center"><img src="https://my-website-1p4.pages.dev/projects/jeff/jeff-top.png" alt="Jeff" width="720"></p>

Small voice-controlled ground robot. A Jetson Orin Nano does perception and decisions; an Arduino runs the wheels, servos and a hardware safety stop. Everything runs on-device: no cloud API.

Status: working prototype. Solo build covering hardware, firmware and software.

## Repository

| Path | Contents |
|---|---|
| [`ros2_ws/`](ros2_ws) | Current stack: ROS 2 Humble packages, launch, config, URDF, motor calibration tool |
| [`firmware/Arduino_JEFF_v3/`](firmware/Arduino_JEFF_v3) | Current base firmware: PI wheel-speed loop, 20 Hz telemetry, watchdog |
| [`legacy/`](legacy) | v1 single-process Python loop: Whisper → Ollama LLM → Piper, YOLO navigation |
| [`firmware/legacy/`](firmware/legacy) | v1/v2 firmware for the legacy loop (text commands, 9600 baud) |
| [`cad/`](cad) | Enclosure STLs (current + v1) and printed sensor/speaker mounts |

## Hardware

| Subsystem | Parts |
|---|---|
| Compute | NVIDIA Jetson Orin Nano Super (JetPack 6, Ubuntu 22.04) |
| Base controller | Arduino Uno R4 (Uno R3 also compiles), 2× Adafruit Motor Shield V2 (I²C 0x60 / 0x61) |
| Drive | 2× DC gear motor with encoders (D2 right, D3 left) |
| Sensing | USB camera, HC-SR04 ultrasonic (TRIG D7, ECHO D8) |
| Head | Pan servo (D10) carries camera + ultrasonic, tilt servo (D9) carries camera |
| Audio | ReSpeaker Lite USB mic, PAM8403 amplifier, Visaton K50 speaker |
| Power | 12 V LiFePO4; separate supplies for motors/Arduino and Jetson |
| Structure | Laser-cut MDF base, 3D-printed enclosure (Bambu A1) |

## Architecture (ROS 2)

```
text_input ─/jeff/text─▶ command_parser ─/jeff/command─▶ behavior ─/cmd_vel─▶ safety ─/cmd_vel_safe─▶ arduino_bridge ─serial─▶ Arduino v3
                                                          ▲    │                ▲                          │
                          detector ─/jeff/detections──────┘    └─/jeff/pan_cmd──┼──────────────────────────┤
                                                                                └── /range, /joint_states, /odom, TF ◀─┘
```

| Package | Nodes |
|---|---|
| `jeff_base` | `arduino_bridge`: serial ↔ ROS, differential-drive odometry, range, pan angle. `safety`: velocity filter between behaviors and motors |
| `jeff_behavior` | `command_parser`: rule-based text → command JSON. `behavior`: drive, turn, look, scan, explore, go-to-object, follow. `text_input`: keyboard stand-in for the mic |
| `jeff_vision` | `detector`: camera + YOLO11n with tracking on GPU (`imgsz` 320, 15 fps) |
| `jeff_bringup` | `jeff.launch.py`, `config/jeff.yaml` (all tuning), `urdf/jeff.urdf` |

Design rules:
- Jetson decides, Arduino only executes. No behavior logic in firmware.
- Every motion command passes `/cmd_vel → safety → /cmd_vel_safe`. Teleop goes through the same path.
- `/odom`, TF tree, URDF and the `cmd_vel` chain follow the Nav2 interfaces, so SLAM/Nav2 can be added without changes.
- Parser, behaviors, odometry, protocol and safety are plain Python, unit-tested without ROS (`*/test`).

## Serial protocol (v3, 115200 baud, `\n`-terminated)

| Jetson → Arduino | |
|---|---|
| `V <l_tps> <r_tps>` | Wheel speed targets, encoder ticks/s, signed |
| `W <l_pwm> <r_pwm>` | Raw PWM −255…255, bypasses speed loop (calibration) |
| `H` / `K` | Halt / keepalive |
| `P <deg>` / `T <deg>` | Pan / tilt 0…180 (90 = ahead / level) |
| `L <cm>` | Firmware safety distance 5…100 cm |
| `G <kff> <kp> <ki> <pwm_min>` | Speed-loop gains ×1000, stored in EEPROM |
| `Q` | Print gains |

| Arduino → Jetson | |
|---|---|
| `E <ms> <l_ticks> <r_ticks> <dist_cm> <pan_deg> <flags>` | Every 50 ms. Cumulative signed ticks, `dist 999` = no echo. Flags: bit0 watchdog, bit1 safety stop, bit2 raw PWM |
| `! <msg>` | Boot banner, errors, replies |

Firmware timing: 50 Hz speed loop (feed-forward + PI, static-friction PWM offset), 20 Hz telemetry, 60 ms ultrasonic ping, 500 ms command watchdog.

## Safety layers

| Layer | Behavior |
|---|---|
| Firmware | Stops forward motion below `firmware_safety_cm` (12 cm) when the head faces forward (±20°); stops all motors after 500 ms without a command |
| `safety` node | Clamp 0.20 m/s, 1.5 rad/s. Linear slow-down from 0.45 m, stop at 0.15 m. Blocks forward motion if range is stale (> 0.5 s) or head is turned > 20°. Acceleration limit on speed-up only, braking is instant. E-stop on `/jeff/estop` |
| Behaviors | Abort when odometry shows no motion despite a command; per-behavior timeouts |

Limitation: a single HC-SR04 only sees a narrow forward cone. Chair legs, cables and low obstacles are missed.

## Legacy stack (v1)

Single Python process in [`legacy/`](legacy), kept for reference.

```
mic ─▶ RMS-threshold VAD ─▶ faster-whisper (tiny, CPU) ─▶ wake word "Jeff"
        ├─ "go to <object>"  ─▶ YOLO class match ─▶ visual-servo loop
        ├─ motion keywords    ─▶ regex parser ─▶ Arduino text command
        └─ anything else      ─▶ Ollama (Qwen 3.5) + optional camera frame ─▶ streamed reply ─▶ Piper TTS
                                   └─ optional trailing [CMD:...] tag ─▶ Arduino
```

- LLM can only move the robot by emitting one explicit `[CMD:...]` tag at the end of a reply ([`jeff_system_prompt.txt`](legacy/jeff_system_prompt.txt)). The tag is stripped from speech.
- Replies are spoken sentence by sentence while tokens stream, via a TTS worker thread.
- Go-to-object: target centered in the middle 25 % of the frame, proportional turn of 15–45° otherwise; arrive at < 20 cm ultrasonic range or bounding box > 30 % of the frame; short detection memory bridges lost frames; search by 30° turns, give up after 12.

## Lessons

- **LLM latency:** a 4B Qwen model takes ~10 s per reply on the Orin Nano. Navigation therefore runs on YOLO; the LLM is used for conversation and scene questions only. v2 removes the LLM from the motion loop entirely (rule-based parser).
- **GPU memory:** Whisper on the GPU fragmented memory and crashed Ollama after a few turns. Fix: Whisper on CPU, YOLO moved to GPU only during navigation.
- **Serial pin conflict:** in v1/v2 the ultrasonic used D0/D1, the USB serial lines to the Jetson. v3 moves it to D7/D8.
- **Open-loop driving:** v1 used timed and tick-count moves. v3 closes the loop per wheel and computes odometry on the Jetson.
- **Swapped drive functions** in early firmware made the robot drive the wrong way; fixed.
- **Jetson setup:** JetPack PyTorch wheels need cuDNN disabled (`torch.backends.cudnn.enabled = False`) with the installed cuDNN 9.3.

## Quick start

Full setup (wiring, ROS 2 install, calibration): [`ros2_ws/README.md`](ros2_ws/README.md).

```bash
# Arduino: flash firmware/Arduino_JEFF_v3 (libs: Adafruit Motor Shield V2, Servo)

# Jetson (ROS 2 Humble)
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
python3 tools/calibrate_motors.py --save         # wheels off the ground
ros2 launch jeff_bringup jeff.launch.py          # vision:=false to skip the camera
ros2 run jeff_behavior text_input                # e.g. "drive forward 50 cm", "go to the chair", "follow me"
```

Tests (no ROS needed):

```bash
cd ros2_ws/src
PYTHONPATH=jeff_base:jeff_behavior python3 -m pytest -q jeff_base/test jeff_behavior/test
```

## Roadmap

- Voice node (wake word + STT) publishing to `/jeff/text`, TTS on `/jeff/say`
- Open-vocabulary detection (YOLO-World / YOLOE)
- 2D LiDAR + `slam_toolbox` + Nav2
- Compact enclosure with removable Jetson drawer (`cad/enclosure`)

## Stack

Python · C++ (Arduino) · ROS 2 Humble · Ultralytics YOLO · OpenCV · Ollama · faster-whisper · Piper · Jetson Orin Nano
