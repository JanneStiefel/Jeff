# Jeff on ROS 2

This replaces the old single-script loop (`main.py` + LLM) with small ROS 2 nodes.
The Jetson decides, the Arduino only drives the motors and reads the sensors, and
every motion command passes through a safety filter. Commands are typed for now
and turned into robot actions by a rule-based parser, with no LLM in the loop.
The pre-ROS scripts are in `legacy/`.

```
 text_input ──/jeff/text──▶ command_parser ──/jeff/command──▶ behavior ──/cmd_vel──▶ safety ──/cmd_vel_safe──▶ arduino_bridge ──serial──▶ Arduino v3
                                                               ▲   │                    ▲                          │
                              detector ──/jeff/detections──────┘   └─/jeff/pan_cmd───────┼──────────────────────────┤
                                                                                         └──── /range, /joint_states, /odom, TF ◀──┘
```

| Package | What it does |
|---|---|
| `jeff_base` | `arduino_bridge` (serial ↔ ROS, wheel odometry, range, pan angle), `safety` (stops/slows near obstacles, refuses to drive forward blind, limits acceleration, stops if commands go stale) |
| `jeff_behavior` | `command_parser` (text → command), `behavior` (drive, turn, scan, explore, go to object, follow), `text_input` (keyboard stand-in for the microphone) |
| `jeff_vision` | `detector`: camera + YOLO with tracking, kept on the GPU |
| `jeff_bringup` | launch file, `config/jeff.yaml` (all tuning lives here), URDF |
| `tools/calibrate_motors.py` | measures the motors and stores speed-loop gains in the Arduino |

Firmware: [`firmware/Arduino_JEFF_v3`](../firmware/Arduino_JEFF_v3/Arduino_JEFF_v3.ino).

---

## 1. Rewire the ultrasonic sensor

| Sensor pin | Old | **New** |
|---|---|---|
| TRIG | D1 | **D7** |
| ECHO | D0 | **D8** |

On an Uno R3, D0/D1 are the USB serial lines to the Jetson, so the sensor and
the serial link were interfering with each other. Encoders stay on D2 (right)
and D3 (left), pan servo on D10, tilt on D9.

## 2. Flash the firmware

The sketch needs the *Adafruit Motor Shield V2* and *Servo* libraries (both already
installed on the Mac). Open `firmware/Arduino_JEFF_v3/Arduino_JEFF_v3.ino` in the Arduino
IDE, pick your board (Uno or Uno R4 Minima both compile) and upload.

Quick check in the Serial Monitor at **115200 baud**: you should see
`! boot jeff_fw_v3` and then `E ...` lines 20 times a second. Hold your hand in front
of the sensor: the 4th number (cm) should change.

## 3. Install ROS 2 Humble on the Jetson

JetPack 6 is Ubuntu 22.04, which matches ROS 2 Humble.

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-humble-ros-base ros-humble-vision-msgs ros-humble-robot-state-publisher \
    ros-humble-tf2-ros ros-humble-teleop-twist-keyboard python3-colcon-common-extensions python3-serial
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
sudo usermod -aG dialout $USER     # serial port access, log out and back in after
```

The detector uses the same `torch` + `ultralytics` you already run Jeff with. ROS runs
the system `python3`, so they must be importable there (`python3 -c "import ultralytics, torch"`).

## 4. Copy and build

From the Mac:

```bash
rsync -av --exclude build --exclude install --exclude log ./ros2_ws jeff:~/
```

On the Jetson:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash          # add this to ~/.bashrc too
```

Copy `yolo11n.pt` (or let ultralytics download it) into the folder you launch from,
or set an absolute path in `config/jeff.yaml` → `detector.model`.

## 5. Calibrate (about 15 minutes, do it once)

1. **Motor gains**, with Jeff on a box so the wheels spin freely:
   ```bash
   python3 ~/ros2_ws/tools/calibrate_motors.py --save
   python3 ~/ros2_ws/tools/calibrate_motors.py --check 1500
   ```
   Put the suggested `max_wheel_tps` into `jeff.yaml`.
2. **Wheel base**: measure the distance between the centers of the two wheels and
   set `arduino_bridge.wheel_base`. `ticks_per_meter` is derived from it and the
   old firmware's "2200 ticks = 180°".
3. **Check on the floor**: launch (step 6) and type `drive 1 meter`. Measure the real distance:
   `ticks_per_meter = (ticks_per_meter shown at startup) × 1.0 / measured`, and set it.
   Then type `turn left 360 degrees`. If it under-turns, increase `wheel_base` a little (and vice versa).
4. **Camera field of view**: set `behavior.camera_hfov_deg` from the camera's datasheet
   (or measure it: the angle between the left and right edge of the image).

## 6. Run

```bash
ros2 launch jeff_bringup jeff.launch.py              # vision:=false to skip the camera
ros2 run jeff_behavior text_input                    # second terminal
```

Things you can type:

| Type | Does |
|---|---|
| `stop` (or just Enter) | stops immediately, cancels anything running |
| `drive forward 50 cm`, `back up`, `go forward 2 meters` | drives a measured distance |
| `turn left`, `turn right 45 degrees`, `turn around`, `spin` | turns by odometry |
| `look left`, `look up`, `look ahead` | moves the head |
| `look around` / `scan` | sweeps the sensor and reports the most open direction |
| `explore` | drives around on its own, scans and turns away when blocked |
| `go to the chair`, `find the bottle`, `come here` | drives to a detected object |
| `follow me` | keeps following a person |
| `{"action": "turn", "angle": 30}` | raw command JSON |

Useful for debugging:

```bash
ros2 topic echo /jeff/status        # what the behavior is doing
ros2 topic echo /jeff/safety        # why the safety filter is limiting motion
ros2 topic echo /range
ros2 topic pub --once /jeff/estop std_msgs/Bool "data: true"   # emergency stop (false to release)
ros2 run teleop_twist_keyboard teleop_twist_keyboard           # manual driving, still goes through safety
```

## Safety layers

1. **Firmware**: stops forward motion when the sensor (looking ahead) reads under
   `firmware_safety_cm`, and stops everything if no command arrives for 0.5 s.
2. **`safety` node**: slows from 45 cm, stops at 15 cm, refuses forward motion when the
   range is stale or the head is turned away, limits acceleration, and has an e-stop topic.
3. **Behaviors**: give up when odometry shows the robot isn't moving although it should
   ("Something is in the way"), and every behavior has a timeout.

The ultrasonic sensor only sees a narrow cone straight ahead. It misses chair legs,
cables and anything low. Drive slowly and stay nearby.

## Testing the logic without the robot

The parser, behaviors, odometry, protocol and safety rules are plain Python. The
behavior tests drive a small simulated robot. From the Mac:

```bash
cd ./ros2_ws/src
PYTHONPATH=jeff_base:jeff_behavior python3 -m pytest -q jeff_base/test jeff_behavior/test
```

## Next steps

- **Voice**: a node that runs wake word + speech-to-text (e.g. sherpa-onnx) and publishes
  to `/jeff/text`. Nothing else changes. A TTS node can speak `/jeff/say`.
- **Open-vocabulary objects**: set `detector.model` to a YOLO-World/YOLOE model and
  `behavior.open_vocabulary: true`, and "go to the red backpack" works.
- **Maps and room-to-room navigation**: add a 2D LiDAR, then `slam_toolbox` + Nav2.
  `/odom`, the TF tree, the URDF and the `/cmd_vel → safety → bridge` path are already
  what Nav2 expects.
